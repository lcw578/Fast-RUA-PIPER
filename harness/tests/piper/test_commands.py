"""Driver-facing behavior on in-memory encoder samples. No ROS graph or hardware."""
import json
import os
import time
from contextlib import nullcontext
from pathlib import Path

import numpy as np
import pytest

from rua_harness.real.piper.calibration import ARCHIVE, load_models


@pytest.fixture
def plant():
    from rua_harness.real.piper.commands import Commands

    data = Path(os.environ["FAST_RUA_PIPER_DATA"])
    models, cfg = load_models(data / ARCHIVE)
    settings = json.loads((data / "calibration/piper_motion.json").read_text())
    arms = {}
    for i, (s, model) in enumerate(models.items()):
        q = [.03, .5, -.6, .1, .3, .2]
        arms[s] = dict(joints=q, tcp=model.fk(q).tolist(), width_m=.0996-i*.0001,
                       joint_velocities_rad_s=[0.]*6,
                       ctrl_mode=1, arm_status=0, err_code=0, motion_status=0, teach_status=0,
                       in_limits=True, control=[*q, .1], joint_stamp=0., pose_stamp=0.)

    class Plant:
        frozen = False
        echo = True
        object_width = 0.

        def __init__(self):
            self.sent = []
            self.calls = []

        def prepare(self, side):
            pass

        def read(self):
            for sample in arms.values():
                if not self.frozen:
                    sample["control_received"] = sample["joint_stamp"] = sample["pose_stamp"] = time.time()
            return {s: a.copy() for s, a in arms.items()}

        def send(self, side, q, width):
            self.sent.append((side, list(q), width))
            self.calls.append(("joint", side, list(q), width))
            if not self.frozen:
                arms[side].update(joints=list(q), tcp=models[side].fk(q).tolist(),
                                  width_m=max(width*.996, self.object_width),
                                  control=[*q, width] if self.echo else None)


    io = Plant()
    return Commands(io, models, settings, writable=True, timeout=.24), io, arms


def test_preview_state_wait_are_passive(plant):
    c, io, arms = plant
    start = c.state()["arms"]["left"]
    assert start["width_m"] == .0996 and start["opening"] == pytest.approx(.996)
    assert start["home_dist_m"] == pytest.approx(0.)
    arms["right"]["width_m"] = .05
    assert c.state()["arms"]["right"]["opening"] == .5
    assert c.goto("left", by=[0,0,.002], dry_run=True)["reached"]
    assert not c.goto("left", xyz=[8,0,0], dry_run=True)["reached"]
    before = time.monotonic()
    assert c.wait(1)["steps"] == 1
    assert time.monotonic() - before >= .066 and not io.sent


def test_goto_preview_counts_only_the_move_j_targets(plant):
    c, io, arms = plant
    start = np.asarray(arms["left"]["tcp"])
    result = c.goto("left", by=[0, 0, .06], dry_run=True)

    assert result["reached"] and result["path"] == "joint"
    assert any("target count: 1" in note for note in result["notes"])
    assert not io.sent
    np.testing.assert_allclose(arms["left"]["tcp"], start)


def test_direct_goto_preflights_self_collision_along_the_joint_path(plant, monkeypatch):
    from rua_harness.real.piper.commands import Refused

    c, io, arms = plant
    checked = []

    def record(side, joints, width, waypoint):
        checked.append((side, list(joints), width, waypoint))

    monkeypatch.setattr(c, "_check_self_collision", record)
    preview = c.goto("left", by=(0, 0, .03), grip="open", dry_run=True)

    assert preview["reached"] and len(checked) >= 3
    assert all(side == "left" and width == .1 for side, _, width, _ in checked)
    # Sample the actual joint interpolation, including the direct Move J midpoint.
    start = np.asarray(arms["left"]["joints"])
    assert np.all(np.max(np.abs(np.diff(np.asarray([start] + [q for _, q, _, _ in checked]), axis=0)), axis=1)
                  <= np.radians(3.1))

    def reject(*args):
        raise Refused("self-collision risk")

    monkeypatch.setattr(c, "_check_self_collision", reject)
    with pytest.raises(Refused, match="self-collision risk"):
        c.goto("left", by=(0, 0, .03))
    assert not io.sent


def test_goto_sends_one_move_j_even_with_one_step_left(plant):
    c, io, arms = plant
    start = np.asarray(arms["left"]["tcp"])
    c.step = 1999
    result = c.goto("left", by=[0, 0, .06])

    assert result["reached"] and result["moved"] and result["path"] == "joint"
    assert any("target count: 1" in note for note in result["notes"])
    assert len(io.sent) == 1
    assert all(item[0] == "left" and item[2] == .1 for item in io.sent)
    np.testing.assert_allclose(result["at"], start[:3, 3] + [0, 0, .06], atol=.0002)


@pytest.mark.parametrize("path", ["tcp", "auto", "swing"])
@pytest.mark.parametrize("dry_run", [False, True])
def test_goto_rejects_removed_segmented_paths_without_sending(plant, path, dry_run):
    from rua_harness.real.piper.commands import Refused

    c, io, _ = plant
    if dry_run:
        result = c.goto("left", by=(0, 0, .002), path=path, dry_run=True)
        assert not result["reached"]
    else:
        with pytest.raises(Refused, match="path must be 'joint'"):
            c.goto("left", by=(0, 0, .002), path=path)
    assert not io.sent and not c.failed and c.step == 0


def test_default_goto_uses_one_joint_move_without_tcp_line_deviation_limit(plant, monkeypatch):
    from rua_harness.real.piper.frames import tool_angles

    c, io, arms = plant
    model = c.models["left"]
    q0 = np.asarray(arms["left"]["joints"])
    q1 = q0 + [-.33, .22, -.28, .22, .2, -.08]
    target = model.fk(q1)
    pitch, yaw, roll = tool_angles(target)

    def exact_ik(goal, seed):
        return q1.copy()

    monkeypatch.setattr(model, "ik", exact_ik)
    monkeypatch.setattr(c, "_check_self_collision", lambda *args: None)
    monkeypatch.setattr(c, "_check_inter_arm_collision", lambda *args: None)

    result = c.goto("left", target[:3, 3], pitch=pitch, yaw=yaw, roll=roll)

    assert result["reached"] and result["path"] == "joint"
    assert len(io.sent) == 1 and io.sent[0][0] == "left"
    np.testing.assert_allclose(io.sent[0][1], q1, atol=1e-12)


def test_default_goto_checks_inter_arm_sweep_and_refuses_before_publish(plant, monkeypatch):
    from rua_harness.real.piper.commands import Refused

    c, io, arms = plant
    checked = []

    def obstruction(side, joints, width, other_arms, waypoint):
        checked.append((side, np.asarray(joints), waypoint))
        if len(checked) == 3:
            raise Refused("inter-arm collision risk")

    monkeypatch.setattr(c, "_check_inter_arm_collision", obstruction)
    with pytest.raises(Refused, match="inter-arm collision risk"):
        c.goto("left", by=(0, 0, .03))

    assert len(checked) >= 3
    assert not io.sent and not c.failed


def test_goto_rechecks_other_arm_snapshot_before_publish(plant):
    from rua_harness.real.piper.commands import Refused

    c, io, arms = plant
    prepare = io.prepare

    def move_other_arm(side):
        prepare(side)
        if side == "left":
            arms["right"]["joints"] = [arms["right"]["joints"][0] + .01,
                                        *arms["right"]["joints"][1:]]

    io.prepare = move_other_arm
    with pytest.raises(Refused, match="right moved while preparing"):
        c.goto("left", by=(0, 0, .01))

    assert not io.sent and not c.failed


def test_default_goto_tries_a_nearby_clear_ik_branch(plant, tmp_path, monkeypatch):
    from rua_harness.real.piper.commands import Refused
    from rua_harness.real.piper.frames import tool_angles

    c, io, arms = plant
    c.waypoints = tmp_path / "waypoints.jsonl"
    model = c.models["left"]
    start = np.asarray(arms["left"]["joints"])
    q_bad = start + [.05, 0, 0, 0, 0, 0]
    q_good = start + [.0, .08, 0, 0, 0, 0]
    target = model.fk(q_good)
    calls = []

    def branches(side, goal, seed, failures, ik_attempts):
        calls.append(np.asarray(seed).copy())
        return [(q_bad, 1), (q_good, 2)]

    def check(side, joints, width, waypoint):
        if np.asarray(joints)[0] > start[0] + .02:
            raise Refused("self-collision risk", reason="self_collision")

    monkeypatch.setattr(model, "ik", lambda goal, seed: q_bad.copy())
    monkeypatch.setattr(c, "_ik_candidates", branches)
    monkeypatch.setattr(c, "_check_self_collision", check)
    monkeypatch.setattr(c, "_check_inter_arm_collision", lambda *args: None)

    pitch, yaw, roll = tool_angles(target)
    result = c.goto("left", target[:3, 3], pitch=pitch, yaw=yaw, roll=roll)

    assert result["reached"] and len(io.sent) == 1
    assert len(calls) == 1
    np.testing.assert_allclose(io.sent[0][1], q_good, atol=1e-12)
    assert json.loads((tmp_path / "goto_preflight.jsonl").read_text())["preflight"] == "passed"
    assert "ik_endpoint_error=1" in result["notes"][1]


def test_goto_logs_rejected_branch_when_a_later_branch_is_accepted(plant, tmp_path, monkeypatch):
    from rua_harness.real.piper.commands import Refused
    from rua_harness.real.piper.kinematics import IKFailure

    c, io, arms = plant
    c.waypoints = tmp_path / "waypoints.jsonl"
    model = c.models["left"]
    seed = np.asarray(arms["left"]["joints"])
    clear = seed + [0, .08, 0, 0, 0, 0]
    target = model.fk(clear)
    ik_calls = []

    def ik(*args):
        ik_calls.append(None)
        if len(ik_calls) == 1:
            raise IKFailure("no solution from primary seed", "ik_no_solution")
        return clear.copy()

    monkeypatch.setattr(model, "ik", ik)
    monkeypatch.setattr(c, "_ik_candidates", lambda *args: [(clear.copy(), 1), (clear.copy(), 2)])
    collision_checks = []

    def reject_first_candidate(side, q, width, label):
        collision_checks.append(label)
        if len(collision_checks) == 1:
            raise Refused("blocked", reason="self_collision", sample=label,
                          pair="test link pair", clearance_mm=-1.)

    monkeypatch.setattr(c, "_check_self_collision", reject_first_candidate)
    monkeypatch.setattr(c, "_check_inter_arm_collision", lambda *args: None)
    monkeypatch.setattr(c, "_check_inter_arm_collision", lambda *args: None)
    from rua_harness.real.piper.frames import tool_angles

    move = c.goto("left", target[:3, 3], pitch=tool_angles(target)[0], yaw=tool_angles(target)[1],
                  roll=tool_angles(target)[2], dry_run=True)

    assert move["reached"] and not io.sent, move["notes"]
    rows = [json.loads(line) for line in (tmp_path / "goto_preflight.jsonl").read_text().splitlines()]
    [row] = rows
    assert row["preflight"] == "passed"
    assert row["counts"] == {"self_collision": 1, "ik_no_solution": 1}
    ik_failure, collision_failure = row["failures"]
    assert ik_failure["stage"] == "ik_solve" and ik_failure["seed_index"] == 0
    assert collision_failure["candidate"] == "alternative 1"
    assert row["selected"]["candidate"] == "alternative 2"


def test_goto_keeps_preflight_record_when_selected_move_fails(plant, tmp_path, monkeypatch):
    from rua_harness.real.piper.commands import Refused
    from rua_harness.real.piper.kinematics import IKFailure

    c, io, arms = plant
    c.waypoints = tmp_path / "waypoints.jsonl"
    model = c.models["left"]
    q = np.asarray(arms["left"]["joints"]) + [0, .08, 0, 0, 0, 0]
    target = model.fk(q)
    monkeypatch.setattr(model, "ik", lambda *args: (_ for _ in ()).throw(
        IKFailure("primary seed did not converge", "ik_not_converged")))
    monkeypatch.setattr(c, "_ik_candidates", lambda *args: [(q.copy(), 1), (q.copy(), 2)])
    checks = []

    def reject_once(side, joints, width, label):
        checks.append(label)
        if len(checks) == 1:
            raise Refused("one branch failed collision preflight", reason="self_collision",
                          sample=label, pair="test link pair", clearance_mm=-1.)

    monkeypatch.setattr(c, "_check_self_collision", reject_once)
    monkeypatch.setattr(c, "_check_inter_arm_collision", lambda *args: None)
    io.send = lambda *args: io.sent.append(args)
    from rua_harness.real.piper.frames import tool_angles

    angles = tool_angles(target)
    with pytest.raises(RuntimeError, match="arrival unconfirmed"):
        c.goto("left", target[:3, 3], pitch=angles[0], yaw=angles[1], roll=angles[2])

    [row] = [json.loads(line) for line in (tmp_path / "goto_preflight.jsonl").read_text().splitlines()]
    assert row["preflight"] == "passed" and row["selected"]["candidate"] == "alternative 2"
    assert row["counts"] == {"self_collision": 1, "ik_not_converged": 1}
    assert len(io.sent) == 1 and c.failed


def test_default_goto_allows_joint_change_over_point_three_five_radians(plant, monkeypatch):
    from rua_harness.real.piper.frames import tool_angles

    c, io, arms = plant
    model = c.models["left"]
    q0 = np.asarray(arms["left"]["joints"])
    q1 = q0 + [0, 0, 0, 0, 0, .6]
    target = model.fk(q1)
    pitch, yaw, roll = tool_angles(target)
    monkeypatch.setattr(model, "ik", lambda goal, seed: q1.copy())
    monkeypatch.setattr(c, "_check_self_collision", lambda *args: None)
    monkeypatch.setattr(c, "_check_inter_arm_collision", lambda *args: None)

    result = c.goto("left", target[:3, 3], pitch=pitch, yaw=yaw, roll=roll)

    assert result["reached"] and len(io.sent) == 1
    np.testing.assert_allclose(io.sent[0][1], q1, atol=1e-12)


def test_goto_preflights_near_the_goal_before_sending(plant, monkeypatch):
    from rua_harness.real.piper.commands import Refused

    c, io, arms = plant
    top = arms["left"]["tcp"][2][3] + .095

    def obstruction(side, joints, width, waypoint):
        if c.models[side].fk(joints)[2, 3] > top:
            raise Refused("blocked near the goal")

    monkeypatch.setattr(c, "_check_self_collision", obstruction)
    with pytest.raises(Refused, match="blocked near the goal"):
        c.goto("left", by=(0, 0, .10), grip="close")
    assert not io.calls and not c.failed and c.step == 0


@pytest.mark.parametrize("kind", ["self_collision", "inter_arm_collision"])
def test_goto_reports_alternate_path_collision_after_initial_ik_failure(plant, tmp_path, monkeypatch, kind):
    from rua_harness.real.piper.collision import InterArmCollision, SelfCollision
    from rua_harness.real.piper.frames import tool_angles
    from rua_harness.real.piper.kinematics import IKFailure
    from rua_harness.real.piper.server import dispatch

    c, io, arms = plant
    c.waypoints = tmp_path / "waypoints.jsonl"
    q0 = np.asarray(arms["left"]["joints"])
    q1 = q0 + [.12, 0, 0, 0, 0, 0]
    goal = c.models["left"].fk(q1)
    pitch, yaw, roll = tool_angles(goal)
    solves, checks = [], []

    def solve(target, seed):
        solves.append(seed.copy())
        if len(solves) == 1:
            raise IKFailure("no bounded IK solution", "ik_no_solution")
        return q1.copy()

    checker = SelfCollision if kind == "self_collision" else InterArmCollision

    def clearance(self, joints, *args):
        checks.append(joints.copy())
        return (-.001 if len(checks) == 2 else .02), "test link pair"

    monkeypatch.setattr(c.models["left"], "ik", solve)
    monkeypatch.setattr(checker, "minimum_clearance", clearance)
    reply = dispatch(c, dict(name="goto", args=["left", goal[:3, 3].tolist()], kwargs={
        "pitch": pitch, "yaw": yaw, "roll": roll,
    }))
    assert reply["kind"] == "NotExecuted"
    assert f"[{kind}=1, ik_no_solution=1]" in reply["error"]
    row = json.loads((tmp_path / "goto_preflight.jsonl").read_text())
    assert row["counts"] == {"ik_no_solution": 1, kind: 1}
    assert row["arm"] == "left" and not row["dry_run"]
    ik, collision = row["failures"]
    assert ik["stage"] == "ik_solve" and ik["seed_index"] == 0
    assert collision["stage"] == "joint_path" and collision["candidate"] == "alternative 1"
    assert collision["sample"] == "goto alternative sample 1/3"
    assert collision["pair"] == "test link pair" and collision["clearance_mm"] == pytest.approx(-1.)
    assert len(solves) == 15 and len(checks) == 2
    assert not io.sent and not c.failed and c.step == 0 and not c.waypoints.exists()


@pytest.mark.parametrize("reason", ["workspace", "table_height", "joint_limits"])
def test_goto_preview_distinguishes_start_and_goal_refusals(plant, tmp_path, reason):
    c, io, arms = plant
    c.waypoints = tmp_path / "waypoints.jsonl"
    target = np.asarray(arms["left"]["tcp"])[:3, 3].copy()
    stage = "target_pose"
    if reason == "workspace":
        target[0] = c.box[1, 0] + .01
    elif reason == "table_height":
        target[2] = c.floor
    else:
        stage = "start"
        arms["left"]["joints"] = [c.models["left"].limits[0, 1] + .01, *arms["left"]["joints"][1:]]
    preview = c.goto("left", target, dry_run=True)
    assert not preview["reached"] and f"{reason}=1" in preview["notes"][0]
    row = json.loads((tmp_path / "goto_preflight.jsonl").read_text())
    [item] = row["failures"]
    assert row["dry_run"] and item["stage"] == stage and item["reason"] == reason
    assert not io.sent and c.step == 0


def test_goto_records_bounded_ik_solver_outcomes(plant, tmp_path):
    c, io, arms = plant
    c.waypoints = tmp_path / "waypoints.jsonl"
    q0 = np.asarray(arms["left"]["joints"])
    c.models["left"].limits[:] = np.column_stack((q0 - .0001, q0 + .0001))

    result = c.goto("left", by=(0, 0, .02), dry_run=True)

    assert not result["reached"] and "ik_no_solution=15" in result["notes"][0]
    row = json.loads((tmp_path / "goto_preflight.jsonl").read_text())
    assert row["counts"] == {"ik_no_solution": 15}
    assert [item["seed_index"] for item in row["failures"]] == list(range(15))
    for item in row["failures"]:
        assert len(item["solver_attempts"]) == 2
        assert all(attempt["error_mm"] > .5 and "converged" in attempt
                   for attempt in item["solver_attempts"])
    assert not io.sent and not c.failed


def test_goto_distinguishes_solver_nonconvergence_from_endpoint_error(plant, tmp_path, monkeypatch):
    from scipy.optimize import OptimizeResult

    from rua_harness.real.piper import kinematics

    c, io, _ = plant
    c.waypoints = tmp_path / "waypoints.jsonl"

    def iterations_exhausted(residual, start, **kwargs):
        return OptimizeResult(x=start, success=False, status=0, nfev=160)

    monkeypatch.setattr(kinematics, "least_squares", iterations_exhausted)
    preview = c.goto("left", by=(0, 0, .02), dry_run=True)

    assert not preview["reached"] and "ik_not_converged=15" in preview["notes"][0]
    row = json.loads((tmp_path / "goto_preflight.jsonl").read_text())
    assert row["counts"] == {"ik_not_converged": 15}
    assert all(not attempt["converged"] and attempt["evaluations"] == 160
               for item in row["failures"] for attempt in item["solver_attempts"])
    assert not io.sent


def test_goto_records_driver_rounding_limit_at_the_joint_path_stage(plant, tmp_path, monkeypatch):
    from rua_harness.real.piper.frames import tool_angles

    c, io, arms = plant
    c.waypoints = tmp_path / "waypoints.jsonl"
    model = c.models["left"]
    model.limits[0, 1] = .5
    q = np.asarray(arms["left"]["joints"]).copy()
    q[0] = .49999
    goal = model.fk(q)
    pitch, yaw, roll = tool_angles(goal)
    monkeypatch.setattr(model, "ik", lambda *args: q.copy())

    preview = c.goto("left", goal[:3, 3], pitch=pitch, yaw=yaw, roll=roll, dry_run=True)

    assert not preview["reached"] and "joint_limits=1" in preview["notes"][0]
    row = json.loads((tmp_path / "goto_preflight.jsonl").read_text())
    [item] = row["failures"]
    [violation] = item["violations"]
    assert item["stage"] == "joint_path" and item["joint_source"] == "driver_rounded_target"
    assert violation["joint"] == 1 and violation["value_deg"] > violation["max_deg"]
    assert not io.sent


@pytest.mark.parametrize("reason", ["workspace", "table_height"])
def test_goto_records_the_path_sample_that_exceeds_the_pose_guard(plant, tmp_path, monkeypatch, reason):
    from rua_harness.real.piper.frames import tool_angles

    c, io, arms = plant
    c.waypoints = tmp_path / "waypoints.jsonl"
    model = c.models["left"]
    q0 = np.asarray(arms["left"]["joints"])
    q1 = q0 + [.12, 0, 0, 0, 0, 0]
    fk = model.fk
    goal = fk(q1)
    pitch, yaw, roll = tool_angles(goal)

    def blocked_sample(q):
        pose = fk(q)
        if .02 < q[0] - q0[0] < .06:
            if reason == "workspace":
                pose[0, 3] = c.box[1, 0] + .01
            else:
                pose[2, 3] = c.floor
        return pose

    monkeypatch.setattr(model, "fk", blocked_sample)
    monkeypatch.setattr(model, "ik", lambda *args: q1.copy())
    result = c.goto("left", goal[:3, 3], pitch=pitch, yaw=yaw, roll=roll, dry_run=True)

    assert not result["reached"] and f"{reason}=1" in result["notes"][0]
    row = json.loads((tmp_path / "goto_preflight.jsonl").read_text())
    [item] = row["failures"]
    assert item["stage"] == "joint_path" and item["sample"] == "goto sample 1/3"
    assert not io.sent


def test_goto_refusal_survives_a_logging_failure(plant, tmp_path, caplog):
    c, io, _ = plant
    c.waypoints = tmp_path / "absent" / "waypoints.jsonl"
    result = c.goto("right", xyz=[8, 0, .3], dry_run=True)
    assert not result["reached"] and "workspace=1" in result["notes"][0]
    assert "Could not save PiPER goto preflight" in caplog.text and not io.sent


def test_home_uses_session_tcp_and_preserves_target(plant):
    c, io, arms = plant
    start = np.array(arms["left"]["tcp"])
    move = c.goto("left", by=[0,0,.002], gentle=True)
    assert move["moved"] and move["reached"]
    np.testing.assert_allclose(move["at"], start[:3, 3] + [0,0,.002], atol=.0002)
    assert c.state()["arms"]["left"]["home_dist_m"] == pytest.approx(.002, abs=.0002)
    assert io.sent[0][2] == .1
    assert c.home("left")["arms"]["left"][0] < .5
    np.testing.assert_allclose(arms["left"]["tcp"], start, atol=.001)
    assert all(s == "left" for s,*_ in io.sent)
    np.testing.assert_allclose(io.sent[-1][1], [.03, .5, -.6, .1, .3, .2], atol=1e-12)


@pytest.mark.parametrize("opening, expected", [("open", .1), (1, .1), ("close", 0.), (0, 0.)])
def test_gripper_retains_arm_and_reports_measurement(plant, opening, expected):
    c, io, arms = plant
    joints = arms["right"]["joints"].copy()
    g = c.gripper("right", opening)
    assert io.sent[0][:3] == ("right", joints, expected)
    assert g["goal"] == pytest.approx(expected*10)
    assert g["holding"] is False
    assert c.state()["arms"]["right"]["holding"] is False
    assert g["width_m"] == pytest.approx(expected*.996)
    assert g["opening"] == pytest.approx(expected*9.96)


@pytest.mark.parametrize("command", ["gripper", "goto", "preview"])
def test_partial_opening_is_rejected_before_publishing(plant, command):
    c, io, _ = plant
    with pytest.raises(ValueError):
        if command == "gripper":
            c.gripper("right", .5)
        else:
            c.goto("right", by=(0, 0, .002), grip=.5, dry_run=command == "preview")
    assert not io.sent


def test_bad_commands_never_publish(plant):
    from rua_harness.real.piper.commands import Refused
    c, io, arms = plant
    for value in [.25, 1.2, -1, float("nan"), "bad", True]:
        with pytest.raises((ValueError, Refused)):
            c.gripper("right", value)
    with pytest.raises((ValueError, Refused)):
        c.wait(0)
    arms["right"]["err_code"] = 1
    with pytest.raises((RuntimeError, Refused)):
        c.gripper("right", "close")
    assert not io.sent


def test_first_command_uses_fresh_feedback_without_waiting_for_new_stamps(plant):
    c, io, arms = plant
    arms["left"]["control"] = None
    sent = False

    def read():
        nonlocal sent
        if sent:
            stamp = time.time() + .01
            arms["left"].update(joint_stamp=stamp, pose_stamp=stamp)
        return {side: arm.copy() for side, arm in arms.items()}

    def send(side, q, width):
        nonlocal sent
        arms[side].update(joints=list(q), tcp=c.models[side].fk(q).tolist(), width_m=width,
                          control=[*q, width], control_received=time.time() + .01)
        sent = True
        io.sent.append((side, list(q), width))

    io.read = read
    io.send = send

    result = c.gripper("left", "close")

    assert result["holding"] is False and io.sent[0][0] == "left"


@pytest.mark.parametrize("first", ["goto", "home", "gripper"])
def test_first_call_without_echo_uses_measured_companion_target(plant, first):
    c, io, arms = plant
    io.echo = False
    a = arms["left"]
    a.update(control=None, width_m=.042)
    joints = a["joints"].copy()
    assert c.state()["arms"]["left"]["goal"] is None and not io.sent
    if first == "goto":
        assert c.goto("left", by=(0, 0, .002))["reached"]
    elif first == "home":
        assert c.home("left")["arms"]["left"][0] < .001
    else:
        c.gripper("left", "open")
        assert io.sent[0][1] == joints
    if first == "gripper":
        assert len(io.sent) == 1 and io.sent[0][2] == .1
    else:
        assert io.sent
        assert all(item[2] == .042 for item in io.sent)


@pytest.mark.parametrize("echo", [False, True])
def test_contact_keeps_squeeze_through_lift_and_home_then_releases(plant, echo):
    c, io, arms = plant
    io.echo = echo
    if not echo:
        arms["left"]["control"] = None
    io.object_width = .030
    z = arms["left"]["tcp"][2][3]
    grip = c.gripper("left", "close")
    assert grip["holding"] is True and grip["goal"] == 0
    assert grip["width_m"] == .030 and grip["opening"] == pytest.approx(.3)
    assert grip["notes"]
    assert c.wait(1)["steps"] == 1
    assert c.state()["arms"]["left"]["holding"] is True
    lift = c.goto("left", by=(0, 0, .02))
    assert lift["reached"] and lift["at"][2] == pytest.approx(z+.02, abs=.0002)
    state = c.state()["arms"]
    assert state["left"]["goal"] == 0 and state["left"]["holding"] is True
    assert state["right"]["holding"] is None
    assert c.home("left")["arms"]["left"][0] < .001
    assert c.gripper("left", "open")["holding"] is False
    assert c.state()["arms"]["left"]["holding"] is False
    assert io.calls[0][0:2] == ("joint", "left")
    assert io.calls[-1][0:2] == ("joint", "left") and io.calls[-1][3] == .1
    assert all(call[0] == "joint" and call[3] == 0 for call in io.calls[1:-1])


def test_measured_empty_close_and_loss_of_contact_are_not_holds(plant):
    c, io, arms = plant
    io.object_width = .0008
    assert c.gripper("left", "close")["holding"] is False
    c.gripper("left", "open")
    io.object_width = .03
    assert c.gripper("left", 0)["holding"] is True
    arms["left"]["width_m"] = .0006
    assert c.state()["arms"]["left"]["holding"] is False
    assert c.gripper("left", "open")["holding"] is False


def test_compliant_object_can_be_carried_and_released_after_compression(plant):
    c, io, arms = plant
    arms["left"]["control"] = None
    io.echo = False
    io.object_width = .03
    assert c.gripper("left", "close")["holding"] is True
    io.object_width = arms["left"]["width_m"] = .028
    assert c.state()["arms"]["left"]["holding"] is True
    io.object_width = .0265
    assert c.goto("left", by=(0, 0, .02))["reached"]
    assert c.state()["arms"]["left"]["holding"] is True
    io.object_width = arms["left"]["width_m"] = .024
    assert c.gripper("left", "open")["holding"] is False
    assert io.calls[0][0:2] == ("joint", "left")
    assert io.calls[-1][0:2] == ("joint", "left") and io.calls[-1][3] == .1
    assert all(call[0] == "joint" and call[3] == 0 for call in io.calls[1:-1])


def test_explicit_release_uses_stationary_joints_when_gap_becomes_unknown(plant):
    c, io, arms = plant
    io.object_width = .03
    assert c.gripper("left", "close")["holding"] is True
    arms["left"]["width_m"] = .05
    assert c.state()["arms"]["left"]["holding"] is None
    assert c.gripper("left", "open")["holding"] is False
    assert io.sent[-1][1] == io.sent[0][1]


@pytest.mark.parametrize("motion", ["goto", "home"])
def test_squeeze_lost_during_motion_is_reported_and_release_still_works(plant, motion):
    c, io, arms = plant
    io.object_width = .03
    assert c.gripper("left", "close")["holding"] is True
    io.object_width = .0008
    result = c.goto("left", by=(0, 0, .1)) if motion == "goto" else c.home("left")
    assert result["dropped"] is True and result["notes"]
    if motion == "goto":
        assert result["reached"] and len(io.sent) == 2
    assert c.state()["arms"]["left"]["holding"] is False
    assert c.gripper("left", "open")["holding"] is False


def test_first_call_with_frozen_samples_cannot_confirm_arrival(plant):
    c, io, arms = plant
    arms["left"]["control"] = None
    io.frozen = True
    with pytest.raises(RuntimeError, match="arrival unconfirmed"):
        c.gripper("left", "close")
    assert len(io.sent) == 1 and c.failed


def test_goto_confirms_with_small_orientation_feedback_error(plant):
    from scipy.spatial.transform import Rotation

    c, io, arms = plant
    # A 0.134 degree residual at the start of a long, constant-orientation lift.
    start = np.array(arms["right"]["tcp"])
    start[:3, :3] = Rotation.from_euler("z", .134, degrees=True).as_matrix() @ start[:3, :3]
    arms["right"]["tcp"] = start.tolist()
    send = io.send

    def offset(side, target, width):
        send(side, target, width)
        tcp = np.array(arms[side]["tcp"])
        tcp[:3, :3] = Rotation.from_euler("z", .106, degrees=True).as_matrix() @ tcp[:3, :3]
        arms[side]["tcp"] = tcp.tolist()

    io.send = offset
    assert c.goto("right", by=(0, 0, .061))["reached"]
    assert len(io.sent) == 1


def test_goto_waits_for_fresh_stationary_samples(plant):
    c, io, arms = plant
    read = io.read
    n = 0

    def settle():
        nonlocal n
        sample = read()
        if len(io.sent) == 1:
            n += 1
            q = sample["left"]["joints"].copy()
            q[3] += max(0, 4-n)*.01
            sample["left"]["joints"] = q
        return sample

    io.read = settle
    assert c.goto("left", by=(0, 0, .1))["reached"]
    assert n >= 6 and len(io.sent) == 1


def test_status_fault_keeps_first_error_even_if_log_path_fails(plant, tmp_path):
    from rua_harness.real.piper.server import dispatch

    c, io, arms = plant
    c.waypoints = tmp_path / "absent" / "waypoints.jsonl"

    def fault(side, *args):
        arms[side]["arm_status"] = 4

    io.send = fault
    reply = dispatch(c, dict(name="goto", args=["right"], kwargs={"by": [0, 0, .02]}))
    assert reply["locked"] and "arm_status=4" in reply["error"]
    assert reply["feedback"]["right"]["arm_status"] == 4


def test_diagnostics_include_failed_waypoint_and_lock(plant, tmp_path):
    from rua_harness.real.piper.server import dispatch

    c, io, arms = plant
    c.waypoints = tmp_path / "waypoints.jsonl"
    # Accept the publication without changing the measured position or command echo.
    io.send = lambda *args: io.sent.append(args)
    reply = dispatch(c, dict(name="goto", args=["right"], kwargs={"by": [0, 0, .1]}))
    assert reply["kind"] == "RobotError" and reply.get("locked")
    assert reply["feedback"]["right"]["width_m"] == arms["right"]["width_m"]
    assert len(io.sent) == 1
    last = json.loads(c.waypoints.read_text())
    assert not last["confirmed"]
    assert last["waypoint"] == 1 and "position" in last["reason"]
    assert last["err_mm"] > last["limit_mm"] and last["err_deg"] <= last["limit_deg"]
    assert last["width_m"] > .09 and last["target_tcp"] != last["actual_tcp"]


@pytest.mark.parametrize("operation", ["goto", "arc", "home"])
@pytest.mark.parametrize("offset, expected_deg", [(.001, .113), (.0043, .487), (.0045, .510)])
def test_small_rotations_use_fixed_orientation_tolerance(plant, tmp_path, operation, offset, expected_deg):
    from rua_harness.real.piper.frames import tool_angles

    c, io, arms = plant
    start = np.array(arms["left"]["tcp"])
    yaw = tool_angles(start)[1] + .19
    if operation == "home":
        c.goto("left", yaw=yaw)
    c.waypoints = tmp_path / "waypoints.jsonl"
    send = io.send

    def wrist_offset(side, q, width):
        send(side, q, width)
        # J4 and J6 stay within joint tolerance while their orientation errors add up.
        actual = np.array(q) + [0, 0, 0, offset, 0, offset]
        arms[side].update(joints=actual.tolist(), tcp=c.models[side].fk(actual).tolist())

    io.send = wrist_offset
    within = expected_deg <= .5
    with nullcontext() if within else pytest.raises(RuntimeError, match="orientation"):
        if operation == "arc":
            c.arc("left", start[:3, 3], .19)
        elif operation == "home":
            c.home("left")
        else:
            c.goto("left", yaw=yaw)
    point = json.loads(c.waypoints.read_text())
    assert point["err_deg"] == pytest.approx(expected_deg, abs=.003)
    assert point["limit_deg"] == .5
    assert point["confirmed"] == within and c.failed != within


def test_preflight_uses_configured_controller_limits(plant):
    from rua_harness.real.piper.commands import Commands

    c, io, arms = plant
    limits = np.degrees(c.models["left"].limits)
    limits[0, 1] = 0.
    settings = dict(allow_motion=True, workspace_m=c.box, table_z_m=c.floor,
                    controller_limits_deg={"left": limits.tolist()})
    constrained = Commands(io, c.models, settings, writable=True, timeout=.24)
    preview = constrained.goto("left", by=(0, 0, .005), dry_run=True)
    assert not preview["reached"] and not io.calls


def test_repeated_blue_block_lift_accepts_settled_feedback(plant, tmp_path):
    c, io, arms = plant
    # Measured before and after the 5 mm lift in robot-zzxzwwzj.
    start = [-.870752148, 2.183430592, -1.727182772, 0., 1.200513524, -.870507932]
    settled = [-.870752148, 2.177412412, -1.736916524, 0., 1.218585508, -.870507932]
    model = c.models["left"]
    arms["left"].update(joints=start, tcp=model.fk(start).tolist(), control=None)
    io.echo = False
    io.object_width = .0578
    assert c.gripper("left", "close")["holding"]
    c.waypoints = tmp_path / "waypoints.jsonl"

    def feedback(side, q, width):
        arms[side].update(joints=settled, tcp=model.fk(settled).tolist())

    io.send = feedback
    for _ in range(2):
        result = c.goto("left", (.281, -.333, .045), pitch=90, yaw=0, roll=0)
        assert result["reached"] and not result["dropped"]
        assert result["err_mm"] == pytest.approx(.599, abs=.001)
    first, repeated = map(json.loads, c.waypoints.read_text().splitlines())
    assert first["limit_mm"] == repeated["limit_mm"] == 1.5


@pytest.mark.parametrize("dz_mm", [.9, 1.4, 1.6])
def test_short_translation_uses_normal_position_tolerance(plant, dz_mm):
    c, io, arms = plant
    io.echo = False
    arms["left"]["control"] = None
    io.send = lambda *args: io.sent.append(args)
    by = (0, 0, dz_mm / 1000)
    if dz_mm <= 1.5:
        result = c.goto("left", by=by)
        assert result["reached"] and result["err_mm"] == pytest.approx(dz_mm)
    else:
        with pytest.raises(RuntimeError, match="position"):
            c.goto("left", by=by)
        assert c.failed
    assert len(io.sent) == 1


def test_close_ignores_brief_pause_before_reaching_empty(plant):
    c, io, arms = plant
    read = io.read
    widths = iter([.063, .043, .043, .043, .043, .02])

    def closing():
        if io.sent:
            arms["right"]["width_m"] = next(widths, .0006)
        return read()

    io.read = closing
    result = c.gripper("right", "close")
    assert result["holding"] is False and result["width_m"] == .0006


@pytest.mark.parametrize("goal, gap", [("close", .0996), ("open", .035)])
def test_unmoved_close_or_incomplete_opening_is_not_a_grasp(plant, goal, gap):
    c, io, arms = plant
    send = io.send

    def stuck(*args):
        send(*args)
        arms["left"]["width_m"] = gap

    io.send = stuck
    with pytest.raises(RuntimeError, match="unconfirmed"):
        c.gripper("left", goal)
    assert c.state()["arms"]["left"].get("holding") is not True


def test_joints_in_tolerance_do_not_hide_tcp_error(plant):
    c, io, arms = plant
    send = io.send

    def displaced(side, target, width):
        send(side, target, width)
        actual = np.array(target) + [.0049, .0049, .0049, 0, .0049, 0]
        arms[side].update(joints=actual.tolist(), tcp=c.models[side].fk(actual).tolist())

    io.send = displaced
    with pytest.raises(RuntimeError, match="unconfirmed"):
        c.goto("left", by=(0, 0, .002))


@pytest.mark.parametrize("side", ["left", "right"])
def test_wrist_quantization_with_stable_tcp_does_not_abort(plant, side):
    c, io, arms = plant
    read = io.read

    def jitter():
        sample = read()
        if io.sent:
            q = sample[side]["joints"].copy()
            q[5] -= .0052332
            sample[side].update(joints=q, tcp=c.models[side].fk(q).tolist())
        return sample

    io.read = jitter
    assert c.goto("left", by=(0, 0, .002))["reached"]
    assert c.goto("left", by=(0, 0, .002))["reached"]


def test_near_full_open_does_not_count_as_contact(plant):
    c, io, arms = plant
    io.object_width = .098
    with pytest.raises(RuntimeError, match="unconfirmed"):
        c.gripper("left", "close")
    assert c.state()["arms"]["left"]["holding"] is not True


def test_a_genuine_other_arm_movement_still_aborts(plant):
    c, io, arms = plant
    send = io.send

    def unexpected_motion(*args):
        send(*args)
        q = arms["right"]["joints"].copy()
        q[0] += .05
        arms["right"].update(joints=q, tcp=c.models["right"].fk(q).tolist())

    io.send = unexpected_motion
    with pytest.raises(RuntimeError, match="unexpected right movement"):
        c.goto("left", by=(0, 0, .002))
    assert len(io.sent) == 1


def test_timeout_does_not_confirm_or_issue_followup(plant):
    c, io, arms = plant
    io.frozen = True
    with pytest.raises(RuntimeError):
        c.gripper("right", "close")
    with pytest.raises(RuntimeError):
        c.home()
    assert len(io.sent) == 1


def test_no_master_echo_accepts_explicit_grip_then_keeps_measured_result(plant):
    from rua_harness.real.piper.commands import Refused

    c, io, arms = plant
    arms["left"]["control"] = None
    send = io.send

    def no_master(*args):
        send(*args)
        arms["left"]["control"] = None

    io.send = no_master
    assert c.goto("left", by=(0, 0, .002), grip="open")["reached"]
    assert c.state()["arms"]["left"]["goal"] == 1.
    assert c.home("left")["arms"]["left"][0] < .001
    assert c.gripper("left", "close")["goal"] == 0
    assert [call[3] for call in io.calls] == [.1, .1, 0.]
    assert [call[0] for call in io.calls] == ["joint", "joint", "joint"]
    arms["left"]["width_m"] = .08
    assert c.state()["arms"]["left"]["goal"] is None
    with pytest.raises(Refused):
        c.goto("left", by=(0, 0, .002))
    assert len(io.calls) == 3


def test_conflicting_driver_echo_cannot_confirm_arrival(plant):
    c, io, arms = plant
    send = io.send
    old = arms["left"]["control"]

    def stale_echo(*args):
        send(*args)
        arms["left"]["control"] = old

    io.send = stale_echo
    with pytest.raises(RuntimeError, match="unconfirmed"):
        c.gripper("left", "close")
    assert len(io.sent) == 1


def test_external_target_change_invalidates_confirmed_command(plant):
    from rua_harness.real.piper.commands import Refused
    c, io, arms = plant
    c.gripper("left", "close")
    arms["left"]["control"] = [*arms["left"]["joints"], .09]
    assert c.state()["arms"]["left"]["goal"] == pytest.approx(.9)
    with pytest.raises(Refused):
        c.goto("left", by=(0., 0., .002))
    assert len(io.sent) == 1


def test_confirmed_echo_remains_after_echo_stream_expires(plant):
    c, io, arms = plant
    c.gripper("left", "close")
    arms["left"]["control"] = None
    assert c.gripper("left", "open")["goal"] == 1.
    assert [cmd[2] for cmd in io.sent] == [0., .1]


@pytest.mark.parametrize("operation", ["goto", "preview", "gripper", "home"])
def test_motion_does_not_reject_noisy_velocity_when_positions_are_stable(plant, operation):
    c, io, arms = plant
    arms["left"]["joint_velocities_rad_s"] = [.3] * 6
    if operation in ("goto", "preview"):
        c.goto("left", by=(0, 0, .002), dry_run=operation == "preview")
    elif operation == "gripper":
        c.gripper("left", "close")
    else:
        c.home("left")
    assert not c.failed


def test_motion_idle_uses_position_when_velocity_feedback_jumps(plant):
    c, io, arms = plant
    arms["left"]["joint_velocities_rad_s"] = [.3] * 6

    c.gripper("left", "open")

    assert io.sent and io.sent[0][0] == "left"


def test_motion_allows_position_drift_immediately_before_publish(plant):
    c, io, arms = plant
    def moving(side):
        q = arms[side]["joints"].copy()
        q[0] += .02
        arms[side]["joints"] = q

    io.prepare = moving
    result = c.goto("right", by=(0, 0, .002))
    assert result["moved"] and io.calls and not c.failed


def test_motion_never_confirms_after_position_moves_or_retries(plant):
    c, io, arms = plant
    send = io.send
    read = io.read

    def moving(side, *args):
        send(side, *args)

    def moving_feedback():
        if io.sent:
            q = arms["right"]["joints"].copy()
            q[3] += .02
            arms["right"]["joints"] = q
        return read()

    io.send = moving
    io.read = moving_feedback
    with pytest.raises(RuntimeError, match="unconfirmed"):
        c.gripper("right", "open")
    assert len(io.sent) == 1


def test_uncertain_publish_blocks_further_commands(plant):
    c, io, arms = plant
    send = io.send

    def uncertain(*args):
        send(*args)
        raise OSError("publication outcome unknown")

    io.send = uncertain
    with pytest.raises(OSError):
        c.gripper("left", "close")
    io.send = send
    with pytest.raises(RuntimeError, match="unconfirmed"):
        c.goto("right", by=(0, 0, .002))
    assert len(io.sent) == 1


def test_robot_reply_carries_confirmation_sample_without_another_read(plant):
    from rua_harness.real.piper.server import dispatch

    c, io, arms = plant
    read = io.read
    samples = []

    def observe():
        samples.append(read())
        return samples[-1]

    io.read = observe
    for name, args in (("goto", ["left"]), ("gripper", ["left", "close"]),
                       ("wait", [1]), ("home", ["left"])):
        samples.clear()
        reply = dispatch(c, dict(name=name, args=args, kwargs={}))
        assert reply["result"]["feedback"] is samples[-1]
        if name != "wait":
            arm = samples[-1]["left"]
            stamps = [s["left"]["joint_stamp"] for s in samples[-3:]]
            assert arm["command_issued"] < stamps[0] < stamps[1] < stamps[2]
        else:
            assert "command_issued" not in samples[-1]["left"]
    preview = dispatch(c, dict(name="goto", args=["left"], kwargs={"dry_run": True}))
    assert "feedback" not in preview["result"]


def test_native_motion_status_does_not_block_stable_feedback(plant):
    c, io, arms = plant
    arms["left"]["motion_status"] = 1
    before = io.read()
    after, _ = c._send("left", before, arms["left"]["joints"], .1,
                       np.asarray(arms["left"]["tcp"]))
    np.testing.assert_allclose(after["left"]["joints"], arms["left"]["joints"])


def test_wait_does_not_require_feedback_timestamps_to_advance(plant):
    c, io, arms = plant
    io.frozen = True
    result = c.wait(2)
    assert result["steps"] == 2
    assert not io.sent


def test_home_restores_exact_zero_pose(plant):
    c, io, arms = plant
    from rua_harness.real.piper.commands import Commands
    for side, a in arms.items():
        a.update(joints=[0.]*6, control=[0.]*6+[.1], tcp=c.models[side].fk([0.]*6).tolist())
    settings = json.loads((Path(os.environ["FAST_RUA_PIPER_DATA"])/"calibration/piper_motion.json").read_text())
    c = Commands(io, c.models, settings, writable=True, timeout=.3)
    c.goto("left", by=[0.,0.,.002])
    result = c.home("left")
    np.testing.assert_allclose(arms["left"]["tcp"], c.home_tcp["left"], atol=.001)
    assert result["arms"]["left"][0] < .001


def test_shared_step_budget_and_wait_units(plant, monkeypatch):
    from rua_harness.real.piper.commands import Refused
    from rua_harness.real.piper.server import dispatch

    c, io, _ = plant
    assert c.state()["step_limit"] == 2000
    now = [0.]
    monkeypatch.setattr(time, "monotonic", lambda: now[0])
    monkeypatch.setattr(time, "sleep", lambda seconds: now.__setitem__(0, now[0]+seconds))
    c.goto("left", dry_run=True)
    assert c.state()["step"] == 0
    with pytest.raises(ValueError):
        c.wait(401)
    result = dispatch(c, dict(name="wait", args=[15], kwargs={}))["result"]
    assert now[0] == pytest.approx(1.) and result["steps_left"] == 1985
    assert result["step_s"] == 1/15
    for _ in range(4):
        c.wait(400)
    with pytest.raises(Refused):
        c.wait(386)
    assert c.state()["step"] == 1615
    c.wait(385)
    assert c.state()["step"] == 2000
    for action in (lambda: c.goto("left"), lambda: c.gripper("right", 1), c.home, lambda: c.wait(1)):
        with pytest.raises(Refused):
            action()
    assert not io.sent


def test_each_confirmed_motion_segment_is_charged_once(plant):
    c, io, _ = plant
    move = c.goto("left", by=(.003, 0, -.003))
    grip = c.gripper("right", "open")
    home = c.home()
    assert len(io.calls) == 4  # goto, gripper, left home, right home
    assert move["steps"] >= 1 and grip["steps"] >= 1 and home["steps"] >= 2
    assert c.state()["step"] == move["steps"] + grip["steps"] + home["steps"]


@pytest.mark.parametrize("side,axis,angle", [("left", "z", 20), ("right", "-z", -20),
                                            ("left", [0, 0, 2], 20)])
def test_arc_turns_position_and_hand_together_and_previews_for_free(plant, side, axis, angle):
    from scipy.spatial.transform import Rotation

    from rua_harness.real.piper.server import dispatch

    c, io, arms = plant
    start = np.array(arms[side]["tcp"])
    center = start[:3, 3] - [.22, 0, 0]
    target = center + [.206732377, .075244432, 0]
    expected = Rotation.from_euler("z", 20, degrees=True).as_matrix() @ start[:3, :3]
    req = dict(name="arc", args=[side, center.tolist(), angle],
               kwargs=dict(axis=axis, grip="close", dry_run=True))
    preview = dispatch(c, req)["result"]
    assert preview["reached"] and not preview["moved"] and preview["steps"] == 0
    np.testing.assert_allclose(preview["target"], target, atol=1e-8)
    assert not io.sent and c.state()["step"] == 0
    np.testing.assert_equal(c.requested[side], start)
    req["kwargs"]["dry_run"] = False
    result = dispatch(c, req)["result"]
    assert result["reached"] and result["moved"] and result["path"] == "arc"
    assert 1 < len(io.sent) <= result["steps"] == c.state()["step"]
    assert result["steps_left"] == 2000 - result["steps"]
    for arm, q, gap in io.sent:
        assert arm == side and gap == 0
        p = c.models[side].fk(q)[:3, 3]
        assert np.linalg.norm(p-center) == pytest.approx(.22, abs=.0002)
    np.testing.assert_allclose(result["at"], target, atol=.0002)
    np.testing.assert_allclose(np.array(arms[side]["tcp"])[:3, :3], expected, atol=.002)
    np.testing.assert_allclose(c.requested[side][:3, :3], expected, atol=1e-8)
    assert c.goto(side, dry_run=True)["target_angles"] == result["target_angles"]


def test_arc_preflight_checks_mesh_collision_along_joint_interpolation(plant, monkeypatch):
    c, io, _ = plant
    checked = []
    monkeypatch.setattr(c, "_check_self_collision",
                        lambda side, joints, width, label: checked.append((side, width, label)))
    start = c.home_tcp["left"]
    center = start[:3, 3] - [.22, 0, 0]

    result = c.arc("left", center, 12, dry_run=True)

    assert result["reached"]
    sample_labels = [label for _, _, label in checked if "arc segment" in label and "sample" in label]
    assert len(sample_labels) > 2
    assert any("sample 0/" in label for label in sample_labels)
    assert any("sample 1/" in label for label in sample_labels)
    assert all(side == "left" and width == pytest.approx(.0996) for side, width, _ in checked)


@pytest.mark.parametrize("angle,axis", [(0, "x"), (181, "y"), (-181, "z"), (True, "x"),
                                         (float("nan"), "x"), (1, (0, 0, 0)), (1, "a"), (1, [1, 2])])
def test_arc_rejects_invalid_arguments_before_sending(plant, angle, axis):
    c, io, _ = plant
    with pytest.raises(ValueError):
        c.arc("left", (0, 0, .3), angle, axis=axis)
    assert not io.sent


def test_arc_checks_later_waypoints_before_gripping(plant, monkeypatch):
    from rua_harness.real.piper.commands import Refused

    c, io, _ = plant
    t = c.home_tcp["left"]
    center = t[:3, 3] - [.22, 0, 0]
    model = c.models["left"]
    solve = model.ik
    checked = []

    def obstruct(target, seed):
        checked.append(target)
        if target[1, 3] > t[1, 3] + .065:
            raise ValueError("late IK failure")
        return solve(target, seed)

    monkeypatch.setattr(model, "ik", obstruct)
    preview = c.arc("left", center, 20, grip="close", dry_run=True)
    assert not preview["reached"] and "late IK failure" in str(preview["notes"]) and len(checked) > 1
    with pytest.raises(Refused, match="late IK failure"):
        c.arc("left", center, 20, grip="close")
    assert not io.sent and c.state()["step"] == 0


def test_arc_read_only_and_insufficient_budget_never_send(plant):
    from rua_harness.real.piper.commands import Refused

    c, io, _ = plant
    center = c.home_tcp["left"][:3, 3] - [.22, 0, 0]
    c.writable = False
    assert c.arc("left", center, 20, dry_run=True)["reached"]
    with pytest.raises(Refused):
        c.arc("left", center, 20)
    c.writable = True
    c.step = 1999
    with pytest.raises(Refused, match="budget"):
        c.arc("left", center, 20)
    assert not io.sent


def test_interrupted_arc_cancels_remaining_motion(plant):
    from rua_harness.real.piper.commands import Refused

    c, io, _ = plant
    center = c.home_tcp["left"][:3, 3] - [.22, 0, 0]

    def prepare(side):
        if io.sent:
            raise Refused("second segment refused")

    io.prepare = prepare
    with pytest.raises(RuntimeError, match="partial"):
        c.arc("left", center, 20)
    with pytest.raises(RuntimeError):
        c.gripper("right", "open")
    assert len(io.sent) == 1 and c.state()["step"] > 0


def test_arc_rejects_a_discontinuous_ik_branch(plant, monkeypatch):
    c, io, arms = plant
    c._check_self_collision = lambda *args: None
    model = c.models["left"]
    start = np.asarray(arms["left"]["joints"], float)
    jump = start.copy()
    jump[0] += .4
    calls = [0]

    def native_ik(target, seed):
        calls[0] += 1
        return jump.copy() if calls[0] == 1 else np.asarray(seed, float).copy()

    monkeypatch.setattr(model, "ik", native_ik)
    center = c.home_tcp["left"][:3, 3] - [.22, 0, 0]
    preview = c.arc("left", center, 20, dry_run=True)
    assert not preview["reached"] and "jump" in str(preview["notes"]) and calls[0] > 0
    assert np.max(np.abs(jump - start)) > .35
    assert not io.sent


def test_arc_halts_when_a_grasp_is_lost(plant):
    c, io, _ = plant
    io.object_width = .03
    assert c.gripper("left", "close")["holding"]
    io.object_width = 0.
    center = c.home_tcp["left"][:3, 3] - [.22, 0, 0]
    result = c.arc("left", center, 20)
    assert result["dropped"] and not result["reached"] and result["skipped"] > 0
    assert len(io.sent) == 2 and io.sent[-1][-1] == 0


def test_arc_rechecks_actual_cost_before_the_next_waypoint(plant, monkeypatch):
    from rua_harness.real.piper.server import dispatch

    c, io, _ = plant
    now = [0.]
    monkeypatch.setattr(time, "monotonic", lambda: now[0])
    monkeypatch.setattr(time, "sleep", lambda seconds: now.__setitem__(0, now[0] + .04))
    center = c.home_tcp["left"][:3, 3] - [.22, 0, 0]
    c.step = 1994  # Six waypoints, but confirmation of the first takes two steps.
    result = dispatch(c, dict(name="arc", args=["left", center.tolist(), 20], kwargs={}))
    assert result["kind"] == "RobotError" and "partial" in result["error"]
    assert result["step"] == c.state()["step"] == 1996
    assert len(io.sent) == 1 and c.failed


def test_final_target_settles_without_charging_beyond_limit(plant, monkeypatch):
    from rua_harness.real.piper.commands import Refused

    c, io, _ = plant
    now = [0.]
    monkeypatch.setattr(time, "monotonic", lambda: now[0])
    monkeypatch.setattr(time, "sleep", lambda seconds: now.__setitem__(0, now[0] + .04))
    c.step = 1999
    assert c.gripper("right", 1)["steps"] == 1
    assert c.state()["step"] == 2000
    with pytest.raises(Refused):
        c.goto("right")
    assert len(io.sent) == 1


def test_home_returns_directly_without_an_automatic_lift(plant):
    c, io, _ = plant
    c.goto("left", by=(.003, 0, -.003))
    sends_before_home = len(io.sent)
    c.step = 1999

    result = c.home("left")

    assert result["arms"]["left"][0] < .5
    assert len(io.sent) == sends_before_home + 1


@pytest.mark.parametrize("axis,angle", [("x", 1), ("y", -4), ((1, 1, 1), 3)])
def test_arc_uses_the_world_axis_for_off_plane_rotations(plant, axis, angle):
    from scipy.spatial.transform import Rotation

    from rua_harness.benches.pose import rotation_of
    from rua_harness.real.piper.frames import NATIVE_FROM_TOOL

    c, io, _ = plant
    t = c.home_tcp["right"]
    center = t[:3, 3] - [.22, 0, 0]
    vector = {"x": (1, 0, 0), "y": (0, 1, 0)}.get(axis, axis)
    rot = Rotation.from_rotvec(np.radians(angle)*np.array(vector)/np.linalg.norm(vector))
    move = c.arc("right", center, angle, axis=axis, dry_run=True)
    assert move["reached"] and not io.sent
    np.testing.assert_allclose(move["at"], center+rot.apply([.22, 0, 0]), atol=.0002)
    np.testing.assert_allclose(rotation_of(*move["angles"]), rot.as_matrix() @ t[:3, :3] @ NATIVE_FROM_TOOL,
                               atol=.002)


def test_arc_checks_interior_even_if_endpoints_are_in_the_workspace(plant):
    c, io, _ = plant
    start = c.home_tcp["left"][:3, 3]
    center = start - [.05, 0, 0]
    c.floor = start[2] - .001
    move = c.arc("left", center, 180, axis="y", dry_run=True)
    assert move["target"][2] == pytest.approx(start[2])
    assert not move["reached"] and "table" in str(move["notes"]) and not io.sent


@pytest.mark.parametrize("side,y", [("left", 0), ("right", -.60)])
def test_large_pitch_preview_preserves_the_requested_rotation(plant, side, y):
    from rua_harness.benches.pose import rotation_of

    c, io, _ = plant
    for pitch, yaw, roll in ((60, 0, 0), (120, 180, 180)):
        move = c.goto(side, [.28, y, .15], pitch=pitch, yaw=yaw, roll=roll, dry_run=True)
        np.testing.assert_allclose(rotation_of(*move["target_angles"]), rotation_of(pitch, yaw, roll), atol=.002)
        assert move["reached"], move["notes"]
        assert -90 <= move["angles"][0] <= 90
        np.testing.assert_allclose(rotation_of(*move["angles"]), rotation_of(pitch, yaw, roll), atol=.002)
    assert not io.sent and c.state()["step"] == 0


@pytest.mark.parametrize("side", ["left", "right"])
def test_zero_start_goto_and_home_each_send_one_move_j(plant, side):
    from rua_harness.benches.pose import rotation_of
    from rua_harness.real.piper.commands import Commands
    from rua_harness.real.piper.frames import NATIVE_FROM_TOOL, tool_angles

    c, io, arms = plant
    model = c.models[side]
    a = arms[side]
    a.update(joints=[0.]*6, tcp=model.fk(np.zeros(6)).tolist(), control=[0.]*6+[.1])
    c = Commands(io, c.models, dict(allow_motion=True, workspace_m=c.box, table_z_m=c.floor),
                 writable=True, timeout=.24)
    # Left task robot-184pb5hn, then the same approach relative to the right base.
    local = np.eye(4)
    local[:3, 3] = [.445, -.085, .14]
    local[:3, :3] = rotation_of(60, 0, 0) @ NATIVE_FROM_TOOL.T
    target = model.world_base @ local
    pitch, yaw, roll = tool_angles(target)
    kw = dict(xyz=target[:3, 3], pitch=pitch, yaw=yaw, roll=roll, grip="open")
    preview = c.goto(side, **kw, dry_run=True)
    assert preview["reached"] and not io.calls
    result = c.goto(side, **kw)
    assert result["reached"] and result["err_mm"] < .5
    assert len(io.sent) == 1

    before_home = len(io.sent)
    assert c.home(side)["arms"][side][0] < .001
    assert len(io.sent) == before_home + 1
    np.testing.assert_array_equal(io.sent[-1][1], np.zeros(6))
    assert all(s == side and width == .1 for s, _, width in io.sent)


def test_home_preflights_both_sides_before_moving_either(plant, monkeypatch):
    from rua_harness.real.piper.commands import Refused

    c, io, arms = plant
    q = c.home_joints["right"].copy()
    q[3] += .6
    arms["right"].update(joints=q.tolist(), tcp=c.models["right"].fk(q).tolist(),
                         control=q.tolist()+[.1])

    def fail_on_right(side, joints, width, waypoint):
        # Both endpoints are clear. Only an interior point on the second arm fails.
        if side == "right" and .36 < joints[3] < .44:
            raise Refused("right collision")

    monkeypatch.setattr(c, "_check_self_collision", fail_on_right)
    with pytest.raises(Refused, match="right collision"):
        c.home()
    assert not io.calls and not c.failed


def test_failed_jump_replan_never_publishes_or_locks(plant, monkeypatch):
    from rua_harness.real.piper.commands import Refused

    c, io, arms = plant
    def discontinuous(t, seed):
        q = np.array(seed)
        q[3] += 1.
        return q

    monkeypatch.setattr(c.models["left"], "ik", discontinuous)
    with pytest.raises(Refused, match="IK endpoint misses target"):
        c.goto("left", by=(0, 0, .01), grip="close")
    assert not io.calls and not c.failed


def test_home_uses_saved_joints_even_when_the_same_tcp_has_another_solution(plant, monkeypatch):
    c, io, arms = plant
    q0 = arms["left"]["joints"].copy()
    altered = np.array(q0)
    altered[3] += .15
    arms["left"].update(joints=altered.tolist(), tcp=c.models["left"].fk(altered).tolist(),
                         control=altered.tolist()+[.1])
    monkeypatch.setattr(c.models["left"], "ik", lambda *args: pytest.fail("home already knows the joint target"))
    c.home("left")
    assert len(io.sent) == 1
    np.testing.assert_array_equal(io.sent[-1][1], q0)


def test_rounded_driver_joint_limit_is_checked_before_motion(plant):
    from rua_harness.real.piper.commands import Refused

    c, io, arms = plant
    c.models["left"].limits[0, 1] = .5
    end = np.array(arms["left"]["joints"])
    end[0] = .49999
    c.home_joints["left"] = end
    with pytest.raises(Refused, match="joint limits"):
        c.home("left")
    assert not io.calls and not c.failed


def test_move_j_rejects_wrong_joint_branch_even_with_exact_tcp(plant):
    c, io, arms = plant
    send = io.send

    def wrong_branch(side, q, width):
        send(side, q, width)
        arms[side]["joints"][3] += .2

    io.send = wrong_branch
    with pytest.raises(RuntimeError, match="joint error"):
        c.goto("left", by=(0., 0., .02))
    assert len(io.sent) == 1 and c.failed
