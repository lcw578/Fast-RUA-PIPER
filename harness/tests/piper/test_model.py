import numpy as np
import pytest

from rua_harness.real.piper.model import CAMS, SIDES, Buffer, Lens, settings, validate


def shift(x):
    t = np.eye(4)
    t[0, 3] = x
    return t


def fixture():
    cfg = settings()
    cfg["head"]["world_camera"] = shift(0)
    b = Buffer(cfg)
    for i, side in enumerate(SIDES):
        cfg[side].update(world_base=shift(i + 1), ee_camera=shift(0.2), ee_tcp=shift(0.1))
        b.put(side, "pose", 10.0, shift(0.5))
        b.put(side, "joint", 10.0, (np.zeros(6), 0.04))
    for cam in CAMS:
        rgb(b, cam, 10.0)
    return b


def rgb(b, cam, t):
    b.put(cam, "rgb", t, np.zeros((4, 6, 3), np.uint8), "opt")
    b.put(cam, "depth", t + 0.005, np.ones((4, 6), np.float32), "opt")
    b.put(cam, "info", t, Lens(6, 4, [[10, 0, 3], [0, 10, 2], [0, 0, 1]], []), "opt")


def test_distorted_roundtrip():
    lens = Lens(640, 480, [[500, 0, 330], [0, 504, 210], [0, 0, 1]], [0.1, -0.02, 0.001, 0.003, 0])
    p = lens.world((100, 140), 1.2, shift(0.4))
    np.testing.assert_allclose(lens.pixel(p, shift(0.4)), [100, 140], atol=1e-4)
    assert lens.pixel([1, 1, -1], shift(0)) is None
    assert lens.pixel([10, 1, 0.1], shift(0)) is None


def test_wrist_uses_nearest_pose_not_latest():
    b = fixture()
    b.put("left", "pose", 10.08, shift(1.2))
    b.put("left", "joint", 10.08, (np.zeros(6), 0.04))
    snap = b.snapshot(10.09)
    assert snap.ready
    assert snap.arms["left"].pose[0, 3] == 1.2
    for cam, x in zip(CAMS, [0, 1.7, 2.7]):
        view = snap.views[cam]
        np.testing.assert_allclose(view.pick(3, 2), [x, 0, 1])
        assert view.tcps["left"][0, 3] == pytest.approx(1.6)


def test_missing_transforms_are_not_identity():
    b = fixture()
    b.cfg["left"]["world_base"] = None
    s = b.snapshot(10.1)
    assert not s.ready and "left" not in s.views["head"].tcps
    assert s.views["left_wrist"].rgb is not None
    with pytest.raises(ValueError):
        s.views["left_wrist"].pick(3, 2)
    assert s.views["right_wrist"].pick(3, 2)[0] == pytest.approx(2.7)


def test_bad_depth_bounds_and_stale():
    b = fixture()
    s = b.snapshot(10.02)
    v = s.views["head"]
    for z in (0.0, np.nan, np.inf, -1):
        v.depth[2, 3] = z
        with pytest.raises(ValueError):
            v.pick(3, 2)
    with pytest.raises(ValueError):
        v.pick(-1, 2)
    assert not b.snapshot(11).ready
    assert b.snapshot(11).arms["left"].pose is None
    with pytest.raises(ValueError):
        b.snapshot(11).views["head"].pick(3, 2)


def test_sync_limits_and_bad_frames():
    b = fixture()
    rgb(b, "right_wrist", 10.2)
    s = b.snapshot(10.21)
    assert not s.ready and s.skew_ms > 190
    assert s.views["right_wrist"].transform is None
    b.put("head", "depth", 10.0, np.ones((4, 6)), "wrong")
    assert b.snapshot(10.02).views["head"].depth is None
    b = fixture()
    b.put("head", "rgb", 10.15, np.zeros((4, 6, 3), np.uint8), "opt")
    assert b.snapshot(10.16).views["head"].depth is None


def test_config_validation():
    for bad in [np.zeros((4, 4)), np.diag([-1, 1, 1, 1]), [[1]], shift(np.nan)]:
        cfg = settings()
        cfg["left"]["ee_tcp"] = bad
        with pytest.raises(ValueError):
            validate(cfg)
    cfg = settings()
    cfg["left"]["pose"] = cfg["right"]["pose"]
    with pytest.raises(ValueError):
        validate(cfg)


def test_old_info_and_wrong_clock_cannot_create_a_world_point():
    b = fixture()
    b.put("head", "info", 10.18, Lens(6, 4, [[100, 0, 3], [0, 100, 2], [0, 0, 1]], []), "opt")
    assert b.snapshot(10.2).views["head"].lens.k[0, 0] == 10
    b.error("head", "info", "invalid")
    b.put("head", "info", 10.18, Lens(6, 4, [[100, 0, 3], [0, 100, 2], [0, 0, 1]], []), "opt")
    assert b.snapshot(10.2).views["head"].lens is None
    assert not b.snapshot(8).ready


def test_pose_and_joints_skew():
    b = fixture()
    b.put("left", "joint", 10.15, (np.zeros(6), 0.035))
    s = b.snapshot(10.16)
    assert not s.ready and s.arms["left"].issues


def test_depth_pose_is_independent_from_rgb_pose():
    b = fixture()
    b.put("left", "pose", 10.005, shift(0.505))
    v = b.snapshot(10.01).views["left_wrist"]
    assert v.transform[0, 3] == pytest.approx(1.7)
    assert v.pick(3, 2)[0] == pytest.approx(1.705)
    b.cfg["pose_ms"] = 2
    b.error("left", "pose", "reset")
    b.put("left", "pose", 10.0, shift(0.5))
    with pytest.raises(ValueError):
        b.snapshot(10.01).views["left_wrist"].pick(3, 2)
