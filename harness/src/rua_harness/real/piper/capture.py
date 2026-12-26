"""Build the read-only wire observation in the Humble process."""

import numpy as np

from .kinematics import pose_error
from .model import SIDES

FLANGE_MM, FLANGE_DEG = 2.0, 1.0


def _arm(snap, cfg, models, side, stamp=None):
    c = cfg[side]
    if stamp is None:
        # A live read needs the latest message, even if the driver repeated a stamp.
        joint = snap.feedback[side, "joint"][-1]
        stamp = joint.stamp
    else:
        joint = min(snap.feedback[side, "joint"], key=lambda x: abs(x.stamp - stamp))
    pose = min(snap.feedback[side, "pose"], key=lambda x: abs(x.stamp - stamp))
    times = (joint.stamp, pose.stamp, stamp)
    if 1000 * (max(times) - min(times)) > cfg["pose_ms"]:
        raise ValueError(f"{side}: encoder/pose/image out of sync")
    q, width = joint.value
    if width is None or not np.isfinite(width) or width < 0:
        raise ValueError(f"{side}: invalid gripper width")
    reported = c["world_base"] @ pose.value
    # Only the synthetic observer has no physical kinematic model.
    if models is None:
        flange, err, inside = reported, None, None
    else:
        model = models[side]
        flange = model.frames(q)[-1]
        mm, deg = pose_error(flange, reported)
        if mm > FLANGE_MM or deg > FLANGE_DEG:
            raise ValueError(f"{side}: FK mismatch {mm:.3f} mm {deg:.3f} deg")
        err, inside = [mm, deg], model.in_limits(q)
    return dict(
        joints=q.tolist(),
        width_m=float(width),
        joint_stamp=joint.stamp,
        pose_stamp=pose.stamp,
        flange=flange.tolist(),
        tcp=(flange @ c["ee_tcp"]).tolist(),
        in_limits=inside,
        fk_error_mm_deg=err,
    )


def capture(snap, cfg, models):
    if not snap.ready:
        issues = {s: v.issues for s, v in {**snap.views, **snap.arms}.items() if v.issues}
        raise ValueError(f"unready, camera skew {snap.skew_ms} ms, {issues}")
    views, arrays = {}, {}
    arms = {s: _arm(snap, cfg, models, s, snap.views["head"].stamp) for s in SIDES}
    for cam, v in snap.views.items():
        w, h = v.lens.size
        camera = dict(
            width=w, height=h, k=v.lens.k.tolist(), d=v.lens.d.tolist(), stamp=v.stamp, depth_stamp=v.depth_stamp
        )
        if cam == "head":
            camera["world_rgb"] = camera["world_depth"] = v.transform.tolist()
        else:
            side = cam.removesuffix("_wrist")
            for kind, stamp in (("rgb", v.stamp), ("depth", v.depth_stamp)):
                a = _arm(snap, cfg, models, side, stamp)
                camera["world_" + kind] = (np.array(a["flange"]) @ cfg[side]["ee_camera"]).tolist()
                camera[kind + "_feedback"] = a
        views[cam] = camera
        arrays[cam] = (v.rgb, v.depth)
    return dict(
        mode="ros" if models is not None else "demo",
        operator_verified=models is not None and cfg.get("operator_verified", False),
        frame_id=f"{snap.views['head'].stamp:.9f}",
        now=snap.now,
        skew_ms=snap.skew_ms,
        cameras=views,
        arms=arms,
        calibration=cfg.get("calibration"),
        table_z_m=cfg["table_z_m"],
        bases={s: cfg[s]["world_base"].tolist() for s in SIDES},
    ), arrays
