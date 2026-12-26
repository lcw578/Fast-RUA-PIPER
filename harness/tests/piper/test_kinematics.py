"""Integration fixtures use the same dual_piper description as the deployed driver."""
import os
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from rua_harness.real.piper import kinematics as kin


@pytest.fixture(scope="module")
def urdf():
    path = Path(os.getenv("PIPER_DESCRIPTION", str(Path.home() / "piper_ros/src/piper_description")))
    if not path.is_dir() and "PIPER_DESCRIPTION" not in os.environ:
        pytest.skip("Set PIPER_DESCRIPTION to the PiPER description directory")
    return path / "urdf/dual_piper.urdf"


@pytest.fixture(scope="module", params=["left", "right"])
def arm(request, urdf):
    base = np.eye(4)
    if request.param == "right":
        base[:3, :3] = Rotation.from_euler("xyz", [.03, -.01, .05]).as_matrix()
        base[:3, 3] = [-.022, -.614, .017]
    return kin.ArmModel.from_urdf(urdf, request.param, base)


def test_contact_pad_and_jaw_motion(arm):
    np.testing.assert_allclose(arm.ee_tcp[:3, 3], [0, 0, .130789], atol=1e-6)
    assert arm.tool.tip_m == pytest.approx(.1358, abs=1e-6)
    assert arm.tool.max_width_m == pytest.approx(.1)
    scene = arm.scene(np.zeros(6), .040)
    local = np.linalg.inv(scene["frames"][-1]) @ scene["fingers"]
    np.testing.assert_allclose(local[:, 1, 3], [-.020, .020], atol=1e-6)
    assert scene["width"] == .04
    assert arm.scene(np.zeros(6), .093)["width"] == .093
    arm.tool.fingers(.093)
    assert arm.tool.bounds.shape == (3, 2, 3)


def test_fk_vs_independent_controller_reading(arm):
    q = np.deg2rad([.217, .542, -.222, 0, 3.832, 0])
    link = np.linalg.inv(arm.world_base) @ arm.frames(q)[-1]
    np.testing.assert_allclose(link[:3, 3], [.057082, .000216, .207965], atol=.0002)
    np.testing.assert_allclose(link[:3, :3], Rotation.from_euler("xyz", [0, 89.152, .217], degrees=True).as_matrix(),
                               atol=.0003)
    np.testing.assert_allclose(arm.fk(q), arm.world_base @ link @ arm.ee_tcp, atol=1e-9)


def test_bounded_ik_from_offset_seed(arm):
    for q in ([.3, 1.2, -1.0, -.1, .42, -.4], [-.6, .65, -1.4, .25, -.6, .9], [0]*6):
        goal = arm.fk(q)
        solution = arm.ik(goal, np.asarray(q) + [.07, .05, -.06, .03, .08, -.03])
        assert arm.in_limits(solution)
        mm, deg = kin.pose_error(arm.fk(solution), goal)
        assert mm < .2 and deg < .1


def test_invalid_targets_and_state(arm):
    for q in ([0]*5, [np.nan]*6, [[0]*6]):
        with pytest.raises(ValueError):
            arm.fk(q)
    assert not arm.in_limits([0, .1, .001, 0, 0, 0])
    for g in (np.zeros((4, 4)), np.diag([-1, 1, 1, 1]), np.full((4, 4), np.nan), np.eye(3)):
        with pytest.raises(ValueError):
            arm.ik(g, np.zeros(6))
    far = np.eye(4)
    far[0, 3] = 3
    with pytest.raises(ValueError):
        arm.ik(far, np.zeros(6))
    blocked = arm.world_base.copy()
    blocked[:3, 3] -= .7 * blocked[:3, 2]
    with pytest.raises(ValueError, match="no bounded IK"):
        arm.ik(blocked, np.zeros(6))


def test_bad_base_and_wrong_chain(urdf, tmp_path):
    with pytest.raises(ValueError):
        kin.ArmModel.from_urdf(urdf, "other", np.eye(4))
    with pytest.raises(ValueError):
        kin.ArmModel.from_urdf(urdf, "left", np.zeros((4, 4)))
    broken = tmp_path / "broken.urdf"
    broken.write_text(urdf.read_text().replace('parent link="fl_link5"', 'parent link="fr_link5"'))
    with pytest.raises(ValueError, match="fl_joint6"):
        kin.ArmModel.from_urdf(broken, "left", np.eye(4))


def test_profile_preserves_input_and_explicit_tcp(urdf, tmp_path, monkeypatch):
    import json

    from rua_harness.real.piper.calibration import load_models
    from rua_harness.real.piper.model import DEFAULT, SIDES, settings

    monkeypatch.setenv("PIPER_DESCRIPTION", str(urdf.parents[1]))
    raw = json.loads(DEFAULT.read_text())
    for i, side in enumerate(SIDES):
        base = np.eye(4)
        base[1, 3] = -.6 * i
        raw[side]["world_base"] = base.tolist()
    path = tmp_path / "original.json"
    path.write_text(json.dumps(raw))
    models, profile = load_models(path)
    assert settings(path)["left"]["ee_tcp"] is None
    np.testing.assert_allclose(profile["right"]["ee_tcp"], models["right"].tool.nominal_tcp)
    assert profile["calibration"]["tcp_source"]["left"] == "urdf_pad_midpoint"
    assert profile["table_z_m"] is None
    raw = json.loads(path.read_text())
    raw["left"]["ee_tcp"] = np.eye(4).tolist()
    path.write_text(json.dumps(raw))
    models, profile = load_models(path)
    assert profile["calibration"]["tcp_source"]["left"] == "config"
    np.testing.assert_allclose(models["left"].ee_tcp, np.eye(4))
