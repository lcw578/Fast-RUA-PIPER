"""Synchronized RGB-D observations and dual-arm telemetry."""

import numpy as np

from ...errors import Refused
from ...kernel.host import CallFailed
from ...robot import results as R
from ...vision import overlay
from .cameras import PiPERCameras, check_cam
from .controller import PiPERController
from .model import CAMS, STEP_LIMIT, STEP_S

READS = frozenset(("state", "look", "find", "measure", "depth", "image", "camera", "to_pixel", "to_world", "task", "things"))
COMMANDS = ("goto", "arc", "gripper", "home", "wait")


def _outlines(masks, cam):
    if masks is None:
        return []
    out = []
    for item in R.mask_items(masks):
        if isinstance(item, R.Mask):
            if item.cam == cam:
                out.append((item.pixels, f"#{item.id} {item.label}"))
        elif isinstance(item, R.Thing):
            mask = item.masks.get(cam)
            if mask is not None:
                out.append((mask.pixels, f"T{item.id} {item.label}"))
        else:
            raise Refused("look(masks=...): give supplied Masks, Things or a Thing's .masks")
    return out


class PiPERHost:
    def __init__(self, source, instruction, attach, *, sam3=False, record_state=None):
        self.source = source
        self.attach = attach
        self.record_state = record_state
        self.scene = None
        self._dirty = False
        self.controller = PiPERController(None)
        self.robot = getattr(source, "robot", False)
        self.step = 0 if self.robot else None
        self.step_limit = STEP_LIMIT if self.robot else None
        self.arms_only = getattr(source, "arms_only", False)
        self.feedback = None
        initial = self.refresh()
        if self.robot and not self.arms_only:
            initial = self.state()
        start = {s: (a.at, a.angles) for s, a in initial.arms.items()}
        self.task_info = R.TaskInfo(instruction, self.step, self.step_limit, start, task_name="piper", point=initial.left.point)

        if sam3:
            from .perception import PiPERScene

            self.scene = PiPERScene(self)

    def close(self):
        if self.scene is not None:
            self.scene.close()
            self.scene = None

    def refresh(self):
        if self.arms_only:
            return self.state()
        self.meta = self.arrays = self.cameras = self.controller.meta = None
        meta, arrays = self.source.fetch()
        state = self.controller.get_state(meta)
        self.cameras = PiPERCameras(meta, arrays)
        self.controller.meta = self.meta = meta
        self.arrays = arrays
        self._dirty = False
        return state

    def ensure_fresh(self):
        if self._dirty:
            self.refresh()
        return self.cameras

    def dispatch(self, name, args, kwargs):
        if name in ("find", "measure") and self.scene is None:
            raise CallFailed("RobotError", "SAM3 is unavailable in this session")
        if self.robot and name in COMMANDS:
            try:
                return self._command(name, args, kwargs)
            except R.NotFound as exc:
                raise CallFailed("NotFound", str(exc)) from exc
            except (ValueError, TypeError) as exc:
                raise CallFailed("ValueError", str(exc)) from exc
        if self.arms_only and name not in ("task", "state"):
            raise CallFailed("RobotError", "camera calls require --with-cameras")
        if name in COMMANDS:
            raise CallFailed("NotExecuted", "PiPER observation is read-only. No motion was sent.")
        if name not in READS:
            raise CallFailed("RobotError", f"Unknown PiPER tool {name!r}")
        if self.meta is None and name not in ("look", "task", "things") and not (self.robot and name == "state"):
            raise CallFailed("RobotError", "Observation invalidated. Call look() to refresh.")
        try:
            owner = self.scene if name in ("find", "measure") else self
            if owner is self.scene:
                self.ensure_fresh()
            result = getattr(owner, name)(*args, **kwargs)
            if name == "state" and self.robot and self.record_state:
                self.record_state(dict(operation=name, arms=self.feedback["arms"]))
            return result
        except R.NotFound as exc:
            raise CallFailed("NotFound", str(exc)) from exc
        except (ValueError, TypeError) as exc:
            raise CallFailed("ValueError", str(exc)) from exc
        except (OSError, RuntimeError) as exc:
            raise CallFailed("RobotError", str(exc)) from exc

    def task(self):
        self.task_info.step = self.step
        return self.task_info

    def things(self):
        return R.ThingList(self.scene.things() if self.scene is not None else [])

    def state(self):
        if self.robot:
            self.feedback = self.source.call("state")
            if self.arms_only:
                self.meta = self.feedback
            if self.scene is not None:
                for side, arm in self.feedback["arms"].items():
                    if arm.get("holding") is False:
                        self.scene.released(arm["tcp"], hand=side)
            status = self.controller.get_state(self.feedback)
            if status.step is not None:
                self.step = status.step
            status.step, status.step_limit = self.step, self.step_limit
            return status
        return self.controller.get_state()

    def _command(self, name, args, kwargs):
        def plain(v):
            if isinstance(v, (R.Thing, R.Spot, R.ArmStatus)):
                if v.xyz is None:
                    raise R.NotFound("point has no world coordinates")
                v = v.xyz
            if isinstance(v, (list, tuple)):
                return [plain(x) for x in v]
            if isinstance(v, (np.ndarray, np.generic)):
                return v.tolist()
            return v

        motion = name != "wait" and not kwargs.get("dry_run") and not self.arms_only
        scene = self.scene if motion and self.scene and self.scene.records else None
        # A combined goto or arc starts the fingers at the departure pose.
        departure = None
        if scene and name in ("goto", "arc") and kwargs.get("grip") is not None:
            self.state()
            departure = self.feedback["arms"]
        try:
            result = self.source.call(name, plain(args), {key: plain(v) for key, v in kwargs.items()})
        except CallFailed as exc:
            if getattr(exc, "step", None) is not None:
                self.step = exc.step
            if motion and exc.kind == "RobotError":  # May already have sent a target.
                self._dirty = True
            raise
        if "steps_left" in result:
            self.step = self.step_limit - result["steps_left"]
        else:
            self.step += result.get("steps", 0)
            result["steps_left"] = max(0, self.step_limit - self.step)
        if motion or name == "wait":
            self._dirty = True
        # Keep the exact completion sample. Scene updates below may read a later one.
        feedback = result.pop("feedback", None)
        if feedback is not None and self.record_state:
            self.record_state(dict(operation=name, arms=feedback))
        if scene and (name == "gripper" or departure or scene.carried):
            side = result.get("arm")
            if departure and kwargs["grip"] in (1, "open"):
                scene.released(departure[side]["tcp"], hand=side)
            self.state()
            if name == "gripper" or departure:
                arm = self.feedback["arms"][side]
                held = result.get("holding", arm.get("holding"))
                tcp = departure[side]["tcp"] if departure else arm["tcp"]
                if held and side not in scene.by_hand.values():
                    scene.grasped(tcp, hand=side)
                elif held is False or result.get("goal") == 1:
                    scene.released(tcp, hand=side)
        if name in ("goto", "arc"):
            for key in ("at", "angles", "target", "target_angles"):
                result[key] = tuple(result[key])
            return R.Move(**result)
        if name == "gripper":
            return R.Grip(**result)
        if name == "home":
            return R.Homing(**dict(result, arms={s: tuple(err) for s, err in result["arms"].items()}))
        result.setdefault("step_s", STEP_S)
        return R.Waited(**result)

    def camera(self, cam="head"):
        return self.ensure_fresh().views[check_cam(cam)].camera.info()

    def depth(self, cam="head"):
        return self.ensure_fresh().depth_views[check_cam(cam)].depth.copy()

    def image(self, cam="head"):
        return self.ensure_fresh().views[check_cam(cam)].image.copy()

    def to_world(self, cam, xy, *, z=None, pair=None):
        return self.ensure_fresh().to_world(cam, xy, z=z, pair=pair)

    def to_pixel(self, xyz, cam="head"):
        return self.ensure_fresh().to_pixel(xyz, cam)

    def look(self, cams="head", *, grid=False, marks=None, masks=None, crop=None, zoom=None, tile=False, note=None):
        names = list(CAMS) if cams in ("all", None) else [cams] if isinstance(cams, str) else list(cams)
        names = [check_cam(c) for c in names]
        if not names or len(set(names)) != len(names):
            raise ValueError("choose one or more distinct cameras")
        if crop is not None and len(names) != 1:
            raise ValueError("crop requires one camera")
        if masks is None:
            self.refresh()
        try:
            pictures, notes = [], []
            for cam in names:
                img, more = overlay.render(
                    self.cameras.views[cam].image,
                    cam=cam,
                    grid=grid,
                    marks=marks,
                    outlines=_outlines(masks, cam),
                    crop=crop,
                    zoom=zoom,
                    project=lambda p, cam=cam: self.cameras.to_pixel(p, cam),
                )
                pictures.append(img)
                notes.extend(more)
            label = f"{self.meta['frame_id']}" + (f" — {note}" if note else "")
            if tile and len(pictures) > 1:
                self.attach("look", overlay.side_by_side(pictures), f"look {', '.join(names)} @ {label}")
            else:
                for cam, img in zip(names, pictures):
                    self.attach("look", img, f"look {cam} @ {label}")
            return R.Picture(names, f"{', '.join(names)} @ {label}", notes)
        except Exception:
            self.meta = None  # do not bind queries to an image that was never shown
            raise
