"""Convert PiPER feedback to the shared robot status type."""

import numpy as np

from ...robot.results import Status
from .frames import rigid, tool_angles
from .model import SIDES, opening_fraction
from .proxy import ObservedArm


class PiPERController:
    def __init__(self, meta):
        self.meta = meta

    def get_state(self, meta=None):
        meta = self.meta if meta is None else meta
        arms = {}
        for side in SIDES:
            data = meta["arms"][side]
            tcp = rigid(data["tcp"])
            q = np.asarray(data["joints"], float)
            width = float(data["width_m"])
            if q.shape != (6,) or not np.isfinite(q).all() or not np.isfinite(width) or width < 0:
                raise ValueError(f"{side}: invalid feedback")
            arms[side] = ObservedArm(
                arm=side,
                at=tuple(tcp[:3, 3].tolist()),
                angles=tool_angles(tcp),
                point="TCP" if meta.get("operator_verified") else "TCP (unverified)",
                joints=tuple(q.tolist()),
                width_m=width,
                gripper=opening_fraction(width) if meta.get("mode") == "ros" else None,
                holding=data.get("holding"),
                goal=data.get("goal"),
                home_dist_m=data.get("home_dist_m"),
                home_turn_deg=data.get("home_turn_deg"),
                in_limits=data["in_limits"],
            )
        return Status(step=meta.get("step"), step_limit=meta.get("step_limit"), arms=arms)
