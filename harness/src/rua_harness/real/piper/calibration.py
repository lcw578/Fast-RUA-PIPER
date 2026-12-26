"""Pinned camera and arm observation calibration."""
import hashlib
import json
import os
from pathlib import Path

ARCHIVE = 'calibration/archive/2026-12-18-joint-sdqkt6b0/piper_observer.joint-trial.json'
DIGEST = '89b547c04c21786af78b84263636a2cdae787659902772d375fa65fdea2df34c'


def selected_profile(data_dir):
    raw = (Path(data_dir) / ARCHIVE).read_bytes()
    if hashlib.sha256(raw).hexdigest() != DIGEST:
        raise ValueError('joint-sdqkt6b0 calibration digest mismatch')
    return json.loads(raw)


def description():
    ws = Path(os.environ.get("PIPER_ROS_WS", Path.home() / "piper_ros"))
    return Path(os.environ.get("PIPER_DESCRIPTION", ws / "src/piper_description"))


def fingerprints(assets):
    urdf = assets / "urdf/dual_piper.urdf"
    meshes = ["base_link", "gripper_base", *(f"link{i}" for i in range(1, 9))]
    return {"urdf_sha256": hashlib.sha256(urdf.read_bytes()).hexdigest(),
            "mesh_sha256": {name: hashlib.sha256((assets / f"dualmeshes/{name}.STL").read_bytes()).hexdigest()
                            for name in meshes}}


def load_models(config):
    """Build both arm models and resolve missing TCP transforms in memory."""
    from .kinematics import ArmModel
    from .model import SIDES, validate

    assets = description()
    raw = Path(config).read_bytes()
    profile = validate(json.loads(raw))
    if any(isinstance(v, dict) and "tcp_source" in v for v in profile.values()):
        raise ValueError("use the original observer configuration as input")
    meta = profile["calibration"] = dict(
        fingerprints(assets), tcp_source={}, calibration_sha256=hashlib.sha256(raw).hexdigest()
    )
    models = {}
    for side in SIDES:
        c = profile[side]
        model = ArmModel.from_urdf(assets / "urdf/dual_piper.urdf", side, c["world_base"], c["ee_tcp"])
        models[side] = model
        meta["tcp_source"][side] = "urdf_pad_midpoint" if c["ee_tcp"] is None else "config"
        c["ee_tcp"] = model.ee_tcp.copy()
    return models, profile
