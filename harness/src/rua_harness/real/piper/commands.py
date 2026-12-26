"""Fast-RUA operations in the existing Humble process. The driver owns CAN."""
import json
import logging
import math
import time
from collections import Counter
from dataclasses import dataclass, replace

import numpy as np
from scipy.spatial.transform import Rotation

from ...benches.pose import rotation_of
from .frames import NATIVE_FROM_TOOL, tool_angles
from .kinematics import IKFailure, pose_error
from .model import MAX_WAIT, OPEN_M, SIDES, STEP_LIMIT, STEP_S, opening_fraction

JOINT_MATCH_RAD = .008
TCP_MM, TCP_DEG = 1.5, .5
WIDTH_TOL_M = .001
# The fully-open jaw encoder settles about 1.1 mm below the nominal 100 mm
# command on the installed right arm. Keep close and holding checks at 1 mm.
OPEN_WIDTH_TOL_M = .002
HOLD_STABLE_S = .10
MIN_CLOSE_TRAVEL_M = .002
# Both installed arms, motor limit replies (0x473), 2026-12-21, J1..J6.
MOTOR_LIMITS_DEG = ((-150, 150), (0, 180), (-170, 0), (-105, 105), (-78, 78), (-180, 180))
# Maximum joint change between adjacent arc waypoints.
MAX_JOINT_STEP_RAD = .35
ARC_STEP_M, ARC_STEP_DEG = .015, 4.
JOINT_SWEEP_STEP_DEG = 3.
MAX_ARC_WAYPOINTS = 200
LOST_GRIP = "The jaws closed fully while carrying. Possible loss of grip, check the object."


@dataclass
class _Target:
    joints: list
    width: float
    # None until our command has settled. A held object keeps gap > width.
    gap: float | None = None

    @property
    def holding(self):
        if self.gap is None:
            return None
        return self.width == 0 and self.gap > WIDTH_TOL_M

    def tracks_gap(self, gap):
        if self.holding and gap <= self.gap + WIDTH_TOL_M:
            # A compliant object can compress under a continuing close command.
            self.gap = min(self.gap, gap)
            return True
        return abs(self.width - gap) <= WIDTH_TOL_M

    def matches(self, echo):
        return (abs(echo[6] - self.width) <= 1e-6
                and np.max(np.abs(np.subtract(self.joints, echo[:6]))) <= .0001)


def _changed(a, b):
    # The wrist encoder can alternate between adjacent readings 0.30 degrees apart.
    dq = np.abs(np.subtract(a["joints"], b["joints"]))
    return (np.max(dq[:5]) > .003 or dq[5] > JOINT_MATCH_RAD
            or abs(a["width_m"] - b["width_m"]) > WIDTH_TOL_M)


class Refused(ValueError):
    """No target was published."""

    def __init__(self, message, *, reason="other_preflight", **details):
        super().__init__(message)
        self.reason = reason
        self.details = details


class _JointPlanRefused(Refused):
    def __init__(self, arm, failures):
        # Lead with the stage that got furthest. Keep counts before details because
        # the standard task report truncates the error text.
        priority = {"joint_path": 0, "ik_endpoint": 1, "ik_candidate": 2, "ik_solve": 3}
        ordered = sorted(failures, key=lambda row: priority.get(row["stage"], 0))
        self.counts = dict(Counter(row["reason"] for row in ordered))
        counts = ", ".join(f"{reason}={count}" for reason, count in self.counts.items())
        summary = f"{arm} Move J preflight refused [{counts}]. No motion was sent. {ordered[0]['message']}"
        super().__init__(summary)
        self.failures = failures
        self.ik_attempts = []


def _failure(stage, exc, **context):
    details = exc.details if isinstance(exc, Refused) else {}
    if isinstance(exc, IKFailure):
        details = {"solver_attempts": exc.solver_attempts}
    return dict(stage=stage, reason=getattr(exc, "reason", "ik_error"), message=str(exc),
                **details, **context)


def _joint_limit_refusal(message, model, q, source):
    lo, hi = model.limits.T
    indices = np.flatnonzero((q < lo) | (q > hi))
    violations = [dict(joint=int(i + 1), value_deg=float(np.degrees(q[i])),
                       min_deg=float(np.degrees(lo[i])), max_deg=float(np.degrees(hi[i])))
                  for i in indices]
    return Refused(message, reason="joint_limits", joint_source=source, violations=violations)


def _point(value):
    v = np.asarray(value, float)
    if v.shape != (3,) or not np.isfinite(v).all():
        raise ValueError("expected three finite coordinates in metres")
    return v


def _width(opening):
    if isinstance(opening, str):
        opening = {"open": 1., "close": 0.}.get(opening)
    if type(opening) not in (int, float) or opening not in (0, 1):
        raise ValueError("PiPER gripper expects 'open' (1) or 'close' (0)")
    return opening * OPEN_M


def _side(arm):
    if arm not in SIDES:
        raise ValueError("expected left or right")
    return arm


def _arc_axis(axis):
    if isinstance(axis, str):
        name = axis.lower()
        sign = -1 if name.startswith("-") else 1
        if name.startswith(("-", "+")):
            name = name[1:]
        if name not in ("x", "y", "z"):
            raise ValueError("arc axis must be x, y, z, a signed axis or a direction vector")
        return sign * np.eye(3)["xyz".index(name)]
    v = _point(axis)
    length = math.hypot(*v)
    if not math.isfinite(length) or length < 1e-6:
        raise ValueError("arc axis must have a finite nonzero length")
    return v / length


def _arc_pose(start, center, turn):
    rot = Rotation.from_rotvec(turn).as_matrix()
    target = start.copy()
    target[:3, 3] = center + rot @ (start[:3, 3] - center)
    target[:3, :3] = rot @ start[:3, :3]
    return target


def _motion_model(model, limits_deg):
    limits = np.radians(np.asarray(limits_deg, float))
    if limits.shape != (6, 2) or not np.isfinite(limits).all():
        raise ValueError(f"invalid {model.side} controller_limits_deg")
    limits[:, 0] = np.maximum(limits[:, 0], model.limits[:, 0])
    limits[:, 1] = np.minimum(limits[:, 1], model.limits[:, 1])
    if np.any(limits[:, 0] >= limits[:, 1]):
        raise ValueError(f"empty {model.side} joint range")
    return replace(model, limits=limits)


def _driver_joints(q):
    # Stock piper_ros joint_callback converts radians with 1000*180/3.14.
    # Check the actual millidegrees sent to CAN, including the rounding at limits.
    return np.radians(np.rint(np.asarray(q) * 57324.840764) / 1000)


class Commands:
    def __init__(self, io, models, settings, *, writable, timeout):
        self.io = io
        limits = settings.get("controller_limits_deg", {})
        self.models = {s: _motion_model(models[s], limits.get(s, MOTOR_LIMITS_DEG)) for s in SIDES}
        self.writable = writable and settings.get("allow_motion") is True
        self.timeout, self.failed = timeout, False
        self.step = 0
        self.box = np.asarray(settings["workspace_m"], float)
        self.floor = float(settings["table_z_m"])
        if self.box.shape != (2, 3) or not np.isfinite(self.box).all() or not np.isfinite(self.floor):
            raise ValueError("invalid world workspace")
        start = io.read()
        self.waypoints = None
        self.last_feedback = start
        self.home_joints = {s: np.array(start[s]["joints"], float) for s in SIDES}
        self.home_tcp = {s: np.array(start[s]["tcp"]) for s in SIDES}
        self.requested = {s: t.copy() for s, t in self.home_tcp.items()}
        self.local_targets = {}
        self.collision = {}
        self.inter_collision = None

    def _control(self, side, arm, *, display=False, replace_width=False):
        echo = arm["control"]
        target = self.local_targets.get(side)
        if echo is not None:
            if target is None or not target.matches(echo):
                target = _Target(echo[:6], echo[6])
        elif not display and (side not in self.local_targets or (replace_width and target is None)):
            # First command without a master echo. Fill only the omitted part
            # of the seven-position message from this fresh feedback sample.
            return _Target(arm["joints"], arm["width_m"])
        if target is None:
            return None
        joints_match = np.max(np.abs(np.subtract(target.joints, arm["joints"]))) <= JOINT_MATCH_RAD
        if not joints_match or not target.tracks_gap(arm["width_m"]):
            # A lost target is distinct from a new session with no command history.
            self.local_targets[side] = None
            if replace_width and joints_match:
                return target
            return _Target(echo[:6], echo[6]) if display and echo is not None else None
        self.local_targets[side] = target
        return target

    def state(self):
        arms = self.io.read()
        for s, a in arms.items():
            mm, deg = pose_error(a["tcp"], self.home_tcp[s])
            ctrl = self._control(s, a, display=True)
            a.update(home_dist_m=mm/1000, home_turn_deg=deg,
                     opening=opening_fraction(a["width_m"]),
                     goal=None if ctrl is None else ctrl.width/OPEN_M,
                     holding=None if ctrl is None else ctrl.holding)
        stamps = [a["joint_stamp"] for a in arms.values()]
        return dict(arms=arms, table_z_m=self.floor, mode="ros", operator_verified=True,
                    frame_id=f"{max(stamps):.9f}", skew_ms=(max(stamps)-min(stamps))*1000,
                    read_only=not self.writable, step=self.step, step_limit=STEP_LIMIT)

    def _require_budget(self, steps):
        if self.step + steps > STEP_LIMIT:
            raise Refused("operation exceeds remaining action budget")

    def wait(self, n):
        if type(n) is not int or not 1 <= n <= MAX_WAIT:
            raise ValueError(f"wait expects 1..{MAX_WAIT} integer steps")
        self._require_budget(n)
        time.sleep(STEP_S*n)
        current = self.io.read()
        self.step += n
        return dict(steps=n, step_s=STEP_S, feedback=current)

    def _retained_width(self, side, arm):
        ctrl = self._control(side, arm)
        if ctrl is None:
            raise Refused("no confirmed gripper target, use an explicit opening")
        return ctrl.width

    def _before(self):
        if self.failed:
            raise RuntimeError("previous command unconfirmed, no further commands in this session")
        return self.io.read()

    def _prepared(self, side, before, waypoint):
        # Do not reject position drift while preparing the command. The
        # arrival loop below is responsible for confirming the published goal.
        now = self.last_feedback = self.io.read()
        self._healthy(now)
        if now[side]["control"] != before[side]["control"]:
            raise Refused(f"{side} control target changed while preparing the command")
        other = "left" if side == "right" else "right"
        q_delta = np.max(np.abs(np.subtract(now[other]["joints"], before[other]["joints"])))
        width_delta = abs(now[other]["width_m"] - before[other]["width_m"])
        if q_delta > .002 or width_delta > .0005:
            raise Refused(f"{other} moved while preparing the dual-arm collision preflight")
        return now

    @staticmethod
    def _healthy(arms):
        for s, a in arms.items():
            if a["ctrl_mode"] != 1 or a["err_code"] or a["arm_status"]:
                detail = " (target angle exceeds limit)" if a["arm_status"] == 4 else ""
                raise Refused(f"{s} not ready for CAN control or reporting a fault: "
                              f"ctrl_mode={a['ctrl_mode']} arm_status={a['arm_status']}{detail} "
                              f"err_code={a['err_code']}")

    def _check_pose(self, t, *, sample=None):
        xyz = t[:3, 3]
        label = f" at {sample}" if sample else ""
        if not np.isfinite(xyz).all():
            raise Refused(f"non-finite TCP position{label}", reason="invalid_tcp", sample=sample)
        if xyz[2] <= self.floor:
            raise Refused(f"TCP Z={xyz[2]:.4f} m at/below table Z={self.floor:.4f} m{label}",
                          reason="table_height", sample=sample, xyz_m=xyz.tolist(), table_z_m=self.floor)
        if np.any(xyz < self.box[0]) or np.any(xyz > self.box[1]):
            raise Refused(f"TCP {np.round(xyz, 4).tolist()} m outside the configured workspace{label}",
                          reason="workspace", sample=sample, xyz_m=xyz.tolist(), workspace_m=self.box.tolist())

    def _check_self_collision(self, side, joints, width, waypoint):
        from .collision import CollisionRisk, SelfCollision

        if side not in self.collision:
            self.collision[side] = SelfCollision(self.models[side])
        try:
            self.collision[side].check(joints, width, waypoint)
        except CollisionRisk as exc:
            raise Refused(str(exc), reason="self_collision", sample=exc.sample, pair=exc.pair,
                          clearance_mm=exc.clearance_mm) from exc
        except ValueError as exc:
            raise Refused(str(exc), reason="self_collision_check_error", sample=waypoint) from exc

    def _check_inter_arm_collision(self, side, joints, width, other_arms, waypoint):
        from .collision import CollisionRisk, InterArmCollision

        if self.inter_collision is None:
            self.inter_collision = InterArmCollision(self.models["left"], self.models["right"])
        other = "left" if side == "right" else "right"
        other_joints, other_width = other_arms[other]["joints"], other_arms[other]["width_m"]
        if side == "left":
            args = (joints, width, other_joints, other_width)
        else:
            args = (other_joints, other_width, joints, width)
        try:
            self.inter_collision.check(*args, waypoint)
        except CollisionRisk as exc:
            raise Refused(str(exc), reason="inter_arm_collision", sample=exc.sample, pair=exc.pair,
                          clearance_mm=exc.clearance_mm) from exc
        except ValueError as exc:
            raise Refused(str(exc), reason="inter_arm_collision_check_error", sample=waypoint) from exc

    def _check_joint_path(self, side, start, target, width, other_arms, waypoint):
        """Preflight the actual rounded Move J interpolation at 3 degree intervals."""
        model = self.models[side]
        start = np.asarray(start, float)
        target = np.asarray(target, float)
        end = _driver_joints(target)
        if not model.in_limits(start):
            raise _joint_limit_refusal(f"{side} {waypoint}: start exceeds joint limits", model, start, "start")
        if not model.in_limits(target):
            raise _joint_limit_refusal(f"{side} {waypoint}: target exceeds joint limits", model, target, "target")
        if not model.in_limits(end):
            lo, hi = model.limits.T
            j = np.flatnonzero((end < lo) | (end > hi))[0]
            raise _joint_limit_refusal(
                f"{side} {waypoint}: rounded J{j+1}={np.degrees(end[j]):.3f} deg "
                f"outside joint limits [{np.degrees(lo[j]):.3f}, {np.degrees(hi[j]):.3f}] deg",
                model, end, "driver_rounded_target",
            )
        count = max(1, math.ceil(np.max(np.abs(end - start)) / math.radians(JOINT_SWEEP_STEP_DEG)))
        for index in range(count + 1):
            joints = start + (end - start) * (index / count)
            label = f"{waypoint} sample {index}/{count}"
            self._check_pose(model.fk(joints), sample=label)
            self._check_self_collision(side, joints, width, label)
            self._check_inter_arm_collision(side, joints, width, other_arms, label)
        return end

    def _ik_candidates(self, side, target, seed, failures, ik_attempts):
        """Find deterministic alternate local IK branches, nearest to the measured state first."""
        model = self.models[side]
        seed = np.asarray(seed, float)
        lo, hi = model.limits.T
        midpoint = (lo + hi) * .5
        seeds = [seed, midpoint]
        for joint in range(6):
            for fraction in (.25, .75):
                candidate_seed = seed.copy()
                candidate_seed[joint] = lo[joint] + fraction * (hi[joint] - lo[joint])
                seeds.append(candidate_seed)
        solutions = []
        for seed_index, ik_seed in enumerate(seeds, 1):
            try:
                candidate = np.asarray(model.ik(target, ik_seed), float)
            except ValueError as exc:
                failed = _failure("ik_solve", exc, seed_index=seed_index)
                failures.append(failed)
                ik_attempts.append(dict(seed_index=seed_index, outcome="ik_failed", failure=failed))
                continue
            if not model.in_limits(candidate):
                exc = _joint_limit_refusal(f"{side} alternative IK target exceeds joint limits",
                                            model, candidate, "ik_candidate")
                failed = _failure("ik_candidate", exc, seed_index=seed_index)
                failures.append(failed)
                ik_attempts.append(dict(seed_index=seed_index, outcome="outside_joint_limits",
                                        joints_rad=candidate.tolist(), failure=failed))
                continue
            duplicate = next(((old, old_seed) for old, old_seed in solutions
                              if np.max(np.abs(candidate - old)) < 1e-3), None)
            if duplicate is None:
                solutions.append((candidate, seed_index))
                ik_attempts.append(dict(seed_index=seed_index, outcome="candidate", joints_rad=candidate.tolist()))
            else:
                ik_attempts.append(dict(seed_index=seed_index, outcome="duplicate_candidate",
                                        duplicate_of_seed=duplicate[1], joints_rad=candidate.tolist()))
        return sorted(solutions, key=lambda item: float(np.linalg.norm(item[0] - seed)))

    def _plan_joint(self, side, joints, target, width, other_arms):
        model = self.models[side]
        seed = np.asarray(joints, float)
        failures = []
        ik_attempts = []
        if not model.in_limits(seed):
            exc = _joint_limit_refusal(f"{side} start outside joint limits", model, seed, "start")
            raise _JointPlanRefused(side, [_failure("start", exc)])
        try:
            self._check_pose(target)
        except Refused as exc:
            raise _JointPlanRefused(side, [_failure("target_pose", exc)]) from exc

        def preflight(q, label, seed_index, waypoint):
            context = dict(candidate=label, seed_index=seed_index)
            mm, deg = pose_error(model.fk(q), target)
            if mm > .5 or deg > .2:
                exc = Refused(f"{side} IK endpoint misses target by {mm:.2f} mm, {deg:.2f} deg",
                              reason="ik_endpoint_error", error_mm=mm, error_deg=deg)
                failures.append(_failure("ik_endpoint", exc, **context))
                return False
            try:
                self._check_joint_path(side, seed, q, width, other_arms, waypoint)
            except Refused as exc:
                failures.append(_failure("joint_path", exc, **context))
                return False
            return True

        primary = None
        try:
            primary = np.asarray(model.ik(target, seed), float)
        except ValueError as exc:
            failed = _failure("ik_solve", exc, seed_index=0)
            failures.append(failed)
            ik_attempts.append(dict(seed_index=0, outcome="ik_failed", failure=failed))
        if primary is not None:
            ik_attempts.append(dict(seed_index=0, outcome="candidate", joints_rad=primary.tolist()))
            if preflight(primary, "primary", 0, "goto"):
                return primary, dict(failures=failures, ik_attempts=ik_attempts,
                                     selected=dict(candidate="primary", seed_index=0))
        alternatives = self._ik_candidates(side, target, seed, failures, ik_attempts)
        for index, (candidate, seed_index) in enumerate(alternatives, 1):
            if primary is not None and np.max(np.abs(candidate - primary)) < 1e-3:
                continue
            if preflight(candidate, f"alternative {index}", seed_index, "goto alternative"):
                return candidate, dict(failures=failures, ik_attempts=ik_attempts,
                                       selected=dict(candidate=f"alternative {index}", seed_index=seed_index))
        refused = _JointPlanRefused(side, failures)
        refused.ik_attempts = ik_attempts
        raise refused

    def _record_goto_preflight(self, result, report, outcome):
        if self.waypoints is None:
            return
        priority = {"joint_path": 0, "ik_endpoint": 1, "ik_candidate": 2, "ik_solve": 3}
        failures = sorted(report["failures"], key=lambda row: priority.get(row["stage"], 0))
        counts = dict(Counter(row["reason"] for row in failures))
        row = dict(time_s=time.time(), arm=result["arm"], dry_run=result["dry_run"],
                   target_xyz_m=result["target"], target_angles_deg=result["target_angles"],
                   preflight=outcome, counts=counts, failures=report["failures"],
                   ik_attempts=report.get("ik_attempts", []), selected=report.get("selected"))
        try:
            with self.waypoints.with_name("goto_preflight.jsonl").open("a") as stream:
                stream.write(json.dumps(row, allow_nan=False) + "\n")
        except (OSError, ValueError, TypeError) as error:
            logging.warning("Could not save PiPER goto preflight: %s", error)

    def _send(self, side, before, q, width, target, *, operation="gripper", waypoint=1):
        if self.failed:
            raise RuntimeError("previous command unconfirmed, no further commands in this session")
        if not self.writable:
            raise Refused("preview only, execution requires ALLOW_MOTION=1")
        self._require_budget(1)
        model = self.models[side]
        self._check_pose(target)
        if not model.in_limits(q) or not 0 <= width <= OPEN_M:
            raise Refused("invalid joint or gripper target")
        if not model.in_limits(_driver_joints(q)):
            raise Refused("rounded Move J target outside joint limits")
        self.io.prepare(side)
        now = self._prepared(side, before, waypoint)

        command = _Target(list(q), width)
        previous = self.local_targets.get(side)
        carrying = width == 0 and previous is not None and previous.holding is True
        initial_gap = now[side]["width_m"]

        start = time.monotonic()
        issued = sent = time.time()
        self.failed = True
        self.local_targets[side] = None
        steady = 0
        anchor = contact_since = None
        contact_gap = initial_gap
        other = "left" if side == "right" else "right"
        reason = "no fresh joint and pose feedback"
        try:
            self.io.send(side, q, width)
            while time.monotonic() - start < self.timeout:
                time.sleep(.01)
                after = self.last_feedback = self.io.read()
                try:
                    self._healthy(after)
                except Refused as exc:
                    raise RuntimeError(f"command sent, {exc}") from exc
                if _changed(after[other], now[other]):
                    raise RuntimeError(f"unexpected {other} movement after sending {side} command")
                a = after[side]
                if min(a["joint_stamp"], a["pose_stamp"]) <= sent:
                    continue
                sent = max(a["joint_stamp"], a["pose_stamp"])
                mm, deg = pose_error(a["tcp"], target)
                reason = ""
                if mm > TCP_MM:
                    reason = "position"
                elif deg > TCP_DEG:
                    reason = "orientation"
                else:
                    echo = a["control"]
                    matched = (now[side]["control"] is None if echo is None
                               else a["control_received"] >= issued and command.matches(echo))
                    if not matched:
                        reason = "command echo"
                    elif np.max(np.abs(np.subtract(q, a["joints"]))) > JOINT_MATCH_RAD:
                        reason = "joint error"

                gap = a["width_m"]
                held = carrying and gap <= previous.gap + WIDTH_TOL_M
                contact = (width == 0 and gap > WIDTH_TOL_M
                           and initial_gap - gap >= MIN_CLOSE_TRAVEL_M)
                if reason or not contact:
                    contact_since = None
                elif contact_since is None or abs(gap - contact_gap) > .0005:
                    contact_since, contact_gap = a["joint_stamp"], gap
                width_tol = OPEN_WIDTH_TOL_M if width >= OPEN_M else WIDTH_TOL_M
                settled = (abs(gap - width) <= width_tol or held
                           or (contact_since is not None and a["joint_stamp"] - contact_since >= HOLD_STABLE_S))
                if reason or not settled:
                    reason = reason or "gripper"
                    anchor = None
                    continue
                # Count three distinct in-tolerance samples against the same anchor.
                # A moving wrist restarts the window, without publishing again.
                if anchor is None or _changed(a, anchor):
                    anchor, steady = a, 1
                else:
                    steady += 1
                if steady < 3:
                    reason = "waiting for stable feedback"
                    continue
                command.gap = gap
                self.local_targets[side] = command
                a.update(holding=command.holding, dropped=carrying and not command.holding,
                         command_issued=issued)
                self.failed = False
                elapsed = max(1, math.ceil((time.monotonic() - start) / STEP_S))
                charged = min(elapsed, STEP_LIMIT - self.step)
                self.step += charged
                return after, charged
            raise RuntimeError(f"{side} Move J command sent, arrival unconfirmed, no further commands ({reason})")
        except Exception as exc:
            reason = str(exc)
            raise
        finally:
            if self.waypoints is not None:
                a = self.last_feedback[side]
                mm, deg = pose_error(a["tcp"], target)
                row = dict(issued=issued, elapsed_s=time.monotonic()-start, arm=side,
                           operation=operation, waypoint=waypoint, confirmed=not self.failed,
                           mode="Move J", driver_joints_rad=_driver_joints(q).tolist(),
                           target_tcp=np.asarray(target).tolist(), actual_tcp=a["tcp"],
                           target_joints_rad=list(q), actual_joints_rad=a["joints"],
                           err_mm=mm, err_deg=deg, limit_mm=TCP_MM, limit_deg=TCP_DEG,
                           target_width_m=width, width_m=a["width_m"], carrying=carrying,
                           holding=a.get("holding"), joint_stamp=a["joint_stamp"], pose_stamp=a["pose_stamp"],
                           arm_status=a["arm_status"], err_code=a["err_code"], reason=reason,
                           motion_status=a.get("motion_status"), ctrl_mode=a["ctrl_mode"])
                try:
                    with self.waypoints.open("a") as stream:
                        stream.write(json.dumps(row, allow_nan=False) + "\n")
                except (OSError, ValueError, TypeError) as exc:
                    logging.warning("Could not save PiPER waypoint: %s", exc)

    def _joint_target(self, arm, seed, q, label, index):
        model = self.models[arm]
        actual = _driver_joints(q)
        if not model.in_limits(seed) or not model.in_limits(q):
            raise Refused(f"{arm} {label} waypoint {index} exceeds joint limits")
        if not model.in_limits(actual):
            lo, hi = model.limits.T
            j = np.flatnonzero((actual < lo) | (actual > hi))[0]
            raise Refused(f"{arm} {label} waypoint {index}: rounded J{j+1}={np.degrees(actual[j]):.3f} deg "
                          f"outside joint limits [{np.degrees(lo[j]):.3f}, {np.degrees(hi[j]):.3f}] deg")
        delta = np.abs(q - seed)
        if np.max(delta) > MAX_JOINT_STEP_RAD:
            raise Refused(f"{arm} {label} waypoint {index}: J{np.argmax(delta)+1} "
                          f"discontinuous jump of {np.degrees(np.max(delta)):.1f} deg")
        return actual

    def _joint_segment(self, arm, seed, q, width, other_arms, label, index):
        actual = self._joint_target(arm, seed, q, label, index)
        self._check_joint_path(arm, seed, actual, width, other_arms, f"{label} segment {index}")

    def _check_home_path(self, arm, current, other_arms):
        # A single Move J has a known joint target. Only its endpoint goes through
        # driver rounding. Sample the estimated return path at most 3 degrees apart.
        model = self.models[arm]
        start = np.asarray(current["joints"], float)
        target = self.home_joints[arm]
        end = _driver_joints(target)
        if not all(model.in_limits(q) for q in (start, target, end)):
            raise Refused(f"{arm} home exceeds joint limits")
        self._check_pose(self.home_tcp[arm])
        count = 2 * max(1, math.ceil(np.max(np.abs(end - start)) / math.radians(6)))
        for index, q in enumerate(np.linspace(start, end, count + 1)):
            self._check_pose(model.fk(q))
            self._check_self_collision(arm, q, current["width_m"], f"home sample {index}/{count}")
            self._check_inter_arm_collision(arm, q, current["width_m"], other_arms,
                                            f"home sample {index}/{count}")

    def goto(self, arm, xyz=None, *, by=None, pitch=None, yaw=None, roll=None,
             grip=None, path="joint", dry_run=False, contact=False, gentle=False):
        arm = _side(arm)
        if any(type(flag) is not bool for flag in (dry_run, gentle, contact)):
            raise ValueError("expected boolean motion options")
        before = self._before()
        a = before[arm]
        t = self.requested[arm].copy()
        t[:3, 3] = _point(xyz) if xyz is not None else np.asarray(a["tcp"])[:3, 3]
        if by is not None:
            t[:3, 3] += _point(by)
        if any(x is not None for x in (pitch, yaw, roll)):
            angles = _point([old if x is None else x for old, x in zip(tool_angles(t), (pitch, yaw, roll))])
            t[:3, :3] = rotation_of(*angles) @ NATIVE_FROM_TOOL.T
        width = None if grip is None else _width(grip)
        model = self.models[arm]
        result = dict(arm=arm, target=t[:3, 3].tolist(), target_angles=tool_angles(t),
                      dry_run=dry_run, moved=False, path="joint", steps=0)
        try:
            if path != "joint":
                raise Refused("goto path must be 'joint'")
            if contact:
                raise Refused("goto does not support contact mode")
            collision_width = width if width is not None else a["width_m"]
            q, preflight = self._plan_joint(arm, a["joints"], t, collision_width, before)
        except ValueError as exc:
            if isinstance(exc, _JointPlanRefused):
                self._record_goto_preflight(result, dict(failures=exc.failures,
                                                         ik_attempts=exc.ik_attempts), "refused")
            if not dry_run:
                if isinstance(exc, Refused):
                    raise
                raise Refused(str(exc)) from exc
            return dict(result, reached=False, at=np.asarray(a["tcp"])[:3, 3].tolist(),
                        angles=tool_angles(a["tcp"]), notes=[str(exc)])
        if preflight["failures"]:
            self._record_goto_preflight(result, preflight, "passed")
        result["notes"] = ["Move J target count: 1."]
        if preflight["failures"]:
            counts = dict(Counter(item["reason"] for item in preflight["failures"]))
            details = ", ".join(f"{reason}={count}" for reason, count in counts.items())
            result["notes"].append(f"Rejected IK branches before selection [{details}].")
        if dry_run:
            actual = model.fk(q)
        else:
            if width is None:
                width = self._retained_width(arm, a)
            after, charged = self._send(arm, before, q, width, t, operation="goto")
            self.requested[arm] = t
            sample = after[arm]
            actual = np.asarray(sample["tcp"])
            result.update(moved=True, steps=charged, dropped=sample["dropped"], feedback=after)
            if sample["dropped"]:
                result["notes"].append(LOST_GRIP)
        mm, deg = pose_error(actual, t)
        return dict(result, reached=True, at=actual[:3, 3].tolist(), angles=tool_angles(actual),
                    err_mm=mm, err_deg=deg, lag_mm=0. if dry_run else mm)

    def _arc_plan(self, arm, model, start, joints, center, turn, collision_width, other_arms):
        self._check_pose(start)
        length = math.hypot(*np.cross(turn, start[:3, 3] - center))
        if not math.isfinite(length) or length > MAX_ARC_WAYPOINTS * ARC_STEP_M:
            raise Refused("arc requires too many waypoints")
        count = max(1, math.ceil(length / ARC_STEP_M),
                    math.ceil(math.hypot(*turn) / math.radians(ARC_STEP_DEG)))
        seed = np.asarray(joints)
        plan = []
        for i in range(1, count + 1):
            target = _arc_pose(start, center, turn * (i / count))
            self._check_pose(target)
            q = model.ik(target, seed)
            self._joint_segment(arm, seed, q, collision_width, other_arms, "arc", i)
            plan.append((target, q))
            seed = q
        return plan

    def arc(self, arm, center, angle, *, axis="z", grip=None, dry_run=False):
        arm = _side(arm)
        if type(dry_run) is not bool:
            raise ValueError("dry_run must be a boolean")
        if type(angle) not in (int, float) or not 0 < abs(angle) <= 180:
            raise ValueError("arc angle must be nonzero and at most 180 degrees in magnitude")
        center = _point(center)
        turn = _arc_axis(axis) * math.radians(angle)
        width = None if grip is None else _width(grip)
        before = self._before()
        a = before[arm]
        start = np.asarray(a["tcp"], float)
        model = self.models[arm]
        end = _arc_pose(start, center, turn)
        result = dict(arm=arm, target=_point(end[:3, 3]).tolist(), target_angles=tool_angles(end),
                      path="arc", dry_run=dry_run, moved=False, steps=0)
        try:
            collision_width = width if width is not None else a["width_m"]
            plan = self._arc_plan(arm, model, start, a["joints"], center, turn,
                                  collision_width, before)
        except ValueError as exc:
            if not dry_run:
                raise Refused(str(exc)) from exc
            return dict(result, reached=False, at=start[:3, 3].tolist(),
                        angles=tool_angles(start), notes=[str(exc)])
        if dry_run:
            actual = model.fk(plan[-1][1])
            result["notes"] = [f"{len(plan)} joint waypoints. URDF mesh self-collision checked; exact arc path not guaranteed."]
        else:
            # No driver duration forecast. Each segment costs at least one step.
            if width is None:
                width = self._retained_width(arm, a)
            initial_step = self.step
            for i, (target, q) in enumerate(plan):
                try:
                    self._require_budget(len(plan)-i)
                    after, _ = self._send(arm, before, q, width, target, operation="arc", waypoint=i + 1)
                except Exception as exc:
                    if i:
                        self.failed = True
                        raise RuntimeError(f"arc stopped after partial execution: {exc}") from exc
                    raise
                self.requested[arm] = target
                before = after
                if after[arm]["dropped"]:
                    result.update(dropped=True, notes=[LOST_GRIP], skipped=len(plan)-i-1)
                    break
            actual = np.asarray(after[arm]["tcp"])
            result.update(moved=True, steps=self.step-initial_step, feedback=after)
        mm, deg = pose_error(actual, end)
        return dict(result, reached=not result.get("skipped"), at=actual[:3, 3].tolist(),
                    angles=tool_angles(actual), err_mm=mm, err_deg=deg, lag_mm=0. if dry_run else mm)

    def gripper(self, arm, opening):
        arm = _side(arm)
        width = _width(opening)
        before = self._before()
        a = before[arm]
        ctrl = self._control(arm, a, replace_width=True)
        if ctrl is None:
            raise Refused("driver target and arm feedback disagree")
        q = ctrl.joints
        self._check_self_collision(arm, q, a["width_m"], "gripper sweep start")
        self._check_inter_arm_collision(arm, q, a["width_m"], before, "gripper sweep start")
        count = max(1, math.ceil(abs(width - a["width_m"]) / .01))
        for index, gap in enumerate(np.linspace(a["width_m"], width, count + 1)[1:], 1):
            waypoint = f"gripper sweep {index}/{count}"
            self._check_self_collision(arm, q, gap, waypoint)
            self._check_inter_arm_collision(arm, q, gap, before, waypoint)
        after, steps = self._send(arm, before, q, width, self.models[arm].fk(q))
        sample = after[arm]
        measured = sample["width_m"]
        notes = ["Holding inferred from jaw travel and a stable gap. Verify with a picture."] if sample["holding"] else []
        return dict(arm=arm, goal=width/OPEN_M, opening=opening_fraction(measured),
                    width_m=measured, holding=sample["holding"], steps=steps, notes=notes,
                    feedback=after)

    def home(self, arm="both"):
        if self.failed:
            raise RuntimeError("previous command unconfirmed")
        sides = SIDES if arm == "both" else [_side(arm)]
        self._require_budget(len(sides))
        final = self._before()
        widths = {}
        planned = {side: dict(sample) for side, sample in final.items()}
        for side in sides:
            widths[side] = self._retained_width(side, planned[side])
            self._check_home_path(side, planned[side], planned)
            planned[side] = dict(planned[side], joints=self.home_joints[side].tolist(),
                                 tcp=self.home_tcp[side].copy())

        steps = 0
        notes = []
        for side in sides:
            try:
                target = self.home_tcp[side]
                final, elapsed = self._send(side, final, self.home_joints[side], widths[side], target, operation="home")
                steps += elapsed
                self.requested[side] = target.copy()
                if final[side]["dropped"]:
                    notes.append(f"{side}: {LOST_GRIP}")
            except Exception as exc:
                if steps:
                    self.failed = True
                    raise RuntimeError(f"home incomplete after partial execution: {exc}") from exc
                raise
        return dict(arms={side: pose_error(final[side]["tcp"], self.home_tcp[side]) for side in sides},
                    steps=steps, dropped=bool(notes), notes=notes, feedback=final)
