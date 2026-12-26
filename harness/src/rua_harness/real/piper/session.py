"""Native Session for PiPER. The caller owns the observer connection."""

from ...kernel.host import CallFailed, Stop
from ...runtime.session import Session
from .host import PiPERHost
from .model import CAMS
from .task_skills import load_task_skill


class PiPERSession(Session):
    bench = "piper"
    proxy = "rua_harness.real.piper.proxy"

    def __init__(self, source, instruction=None, *, sam3=False, task_skill=None):
        super().__init__({"task_name": "piper"})
        self.source = source
        self.sam3 = sam3
        self.task_skill = load_task_skill(task_skill)
        self._instruction = instruction or ("Use the existing PiPER ROS topics." if getattr(source, "robot", False)
                                            else "Observe the PiPER workspace. Read only.")
        self.host = None
        self.motion_fault = None

    @property
    def instruction(self):
        return self._instruction

    def open(self, settings, rec, attach):
        if self.task_skill and rec is not None:
            rec.write_text("task_skill.md", self.task_skill["text"])
            rec.write_json("task_skill.json", {key: self.task_skill[key] for key in ("name", "path")})
            rec.event({"kind": "piper_task_skill", "name": self.task_skill["name"]})
        self.host = PiPERHost(self.source, self.instruction, attach, sam3=self.sam3,
                              record_state=rec.state if rec is not None else None)
        self.perception = self.sam3

    def dispatch(self, name, args, kwargs):
        if self.over:
            raise Stop(self.over_text())
        try:
            return self.host.dispatch(name, args, kwargs)
        except CallFailed as exc:
            if not getattr(exc, "locked", False):
                raise
            self.motion_fault = f"robot.{name}: {exc}"
            self.errors.append(self.motion_fault)
            feedback = getattr(exc, "feedback", None)
            if feedback and self.host.record_state:
                self.host.record_state(dict(operation=name, arms=feedback, error=self.motion_fault))
            raise Stop(self.motion_fault) from exc

    def frames(self):
        return {} if self.host.arms_only else {name: self.host.image(name) for name in CAMS}

    def start_pictures(self):
        return list(self.frames().items())

    def _camera_bounds(self):
        if self.host.arms_only:
            return "Arm feedback only. Camera tools are unavailable."
        bounds = []
        for cam, view in self.host.cameras.views.items():
            height, width = view.image.shape[:2]
            bounds.append(f"{cam} x=0..{width-1}, y=0..{height-1}")
        return " / ".join(bounds)

    def card(self, settings):
        meta = self.host.meta
        tag = "replay" if meta.get("replay") else meta["mode"]
        feedback = self.host.feedback if self.host.robot else meta
        read_only = not self.host.robot or feedback["read_only"]
        if not self.host.robot:
            access = "Observation only. State is from the captured frame. Motion and previews are unavailable."
        elif read_only:
            access = ("read-only robot session. Use goto and arc only with dry_run=True. "
                      "Gripper and home are disabled. Report previews as predictions.")
        else:
            access = "live ROS control. Arm and gripper commands move the hardware."
        lines = [
            f"PiPER {tag} task. {self.instruction}",
            access,
            f"table_z_m={feedback['table_z_m']}. SAM3 {'enabled' if self.sam3 else 'disabled'}.",
            self._camera_bounds(),
        ]
        if self.task_skill:
            lines += ["", "## Task-specific skill", "", self.task_skill["text"]]
        if self.step_limit is not None:
            lines.append(f"Native step budget: {self.step_limit} steps shared by both arms.")
        for side, (xyz, angles) in self.host.task_info.start.items():
            pos = tuple(round(v, 5) for v in xyz)
            lines.append(f"Start {side} TCP {pos} m, pitch/yaw/roll {angles} deg, "
                         f"width_m={feedback['arms'][side]['width_m']:.4f}.")
        text = "\n".join(lines)
        return text, dict(mode=tag, frame_id=meta["frame_id"], read_only=read_only,
                          calibration_verified=feedback.get("operator_verified", False),
                          task_skill=self.task_skill["name"] if self.task_skill else None)

    @property
    def step(self):
        return self.host.step if self.host is not None else None

    @property
    def step_limit(self):
        return self.host.step_limit if self.host is not None else None

    @property
    def verdict(self):
        return dict(success=None, step=self.step, step_limit=self.step_limit)

    @property
    def over(self):
        return (self.host is None or self.motion_fault is not None
                or (self.step_limit is not None and self.step >= self.step_limit))

    def over_text(self):
        if self.motion_fault:
            return self.motion_fault
        return "PiPER session closed." if self.host is None else "Action budget exhausted."

    def timing_note(self):
        return "The physical scene can change. Reserve a reply for finish."

    def conclude(self, timeout_s):
        return self.verdict

    def close(self):
        if self.host is not None:
            self.host.close()
            self.host = None
