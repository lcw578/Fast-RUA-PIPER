"""These tests run in the ROS Python, including forward kinematics."""

import numpy as np
import pytest
from test_model import fixture, shift

from rua_harness.real.piper.model import SIDES


class SlidingArm:
    def __init__(self, base):
        self.base = base

    def frames(self, q):
        return [self.base @ shift(q[0])]

    def in_limits(self, q):
        return True


def source():
    b = fixture()
    models = {}
    for side in SIDES:
        models[side] = SlidingArm(b.cfg[side]["world_base"])
        b.error(side, "joint", "reset")
        for dt, x in [(0, 0.5), (0.005, 0.51), (0.080, 0.6)]:
            if dt:
                b.put(side, "pose", 10 + dt, shift(x))
            # The encoder leads the reported translation by 1 mm.
            b.put(side, "joint", 10 + dt, (np.full(6, x + 0.001), 0.093))
    return b, models


def test_motion_discards_rgb_and_depth_captured_before_arrival(monkeypatch):
    from types import SimpleNamespace
    from rua_harness.real.piper import server

    def snapshot(t, depth):
        views = {c: SimpleNamespace(stamp=t, depth_stamp=t) for c in server.CAMS}
        views["right_wrist"].depth_stamp = depth
        return SimpleNamespace(ready=True, views=views)

    frames = iter([snapshot(9.99, 9.99), snapshot(10.01, 9.999), snapshot(10.04, 10.03)])
    monkeypatch.setattr(server, "capture", lambda snap, cfg, models: snap.views["head"].stamp)
    previous = {c: 9.0 for c in server.CAMS}
    frame = server.acquire(lambda: next(frames), {}, None, previous, .1, poll_delay=0, after=10.)
    assert frame == 10.04


def test_observation_review_matches_profile_without_enabling_motion(tmp_path, monkeypatch):
    import json
    from contextlib import nullcontext

    from rua_harness.real.piper import __main__ as observer, server
    from rua_harness.real.piper.calibration import ARCHIVE, DIGEST

    b, models = source()
    config = tmp_path / ARCHIVE
    settings = tmp_path / "calibration/piper_motion.json"
    settings.parent.mkdir()
    monkeypatch.setattr(server, "load_models", lambda path: (
        models, dict(b.cfg, calibration={"calibration_sha256": DIGEST})))

    def observe(cfg, *, robot, arms_only, writable):
        assert not robot and not writable
        return nullcontext((lambda: b.snapshot(10.09), None, None))

    monkeypatch.setattr(observer, "live", observe)
    for digest, expected in [(DIGEST, True), ("different", False)]:
        settings.write_text(json.dumps(dict(
            workspace_frame="world", allow_motion=True,
            calibration_review=dict(status="verified", calibration_sha256=digest))))
        with server.source(config) as (snapshot, cfg, arms, commands):
            assert commands is None
            frame, _ = server.acquire(snapshot, cfg, arms, {}, timeout=.1)
            assert frame.get("operator_verified", False) is expected


def test_fk_at_color_and_depth_times_is_independent_of_latest_feedback():
    from rua_harness.real.piper.capture import capture

    b, models = source()
    meta, arrays = capture(b.snapshot(10.09), b.cfg, models)
    assert meta["arms"]["left"]["tcp"][0][3] == pytest.approx(1.601)
    assert meta["arms"]["left"]["width_m"] == 0.093
    for side, x in zip(SIDES, [1.701, 2.701]):
        v = meta["cameras"][side + "_wrist"]
        assert v["world_rgb"][0][3] == pytest.approx(x)
        assert v["world_depth"][0][3] == pytest.approx(x + 0.01)
    assert arrays["head"][0].shape == (4, 6, 3)


@pytest.mark.parametrize("reason", ["late", "mismatch", "stale", "negative"])
def test_bad_fk_or_stale_never_delivered(reason):
    from rua_harness.real.piper.capture import capture

    b, models = source()
    if reason == "late":
        b.error("left", "joint", "reset")
        b.put("left", "joint", 10.08, (np.zeros(6), 0.02))
    elif reason == "mismatch":
        models["right"].base = shift(2.01)
    elif reason == "negative":
        b.error("left", "joint", "reset")
        b.put("left", "joint", 10, (np.full(6, 0.5), -0.03))
    with pytest.raises(ValueError):
        capture(b.snapshot(11 if reason == "stale" else 10.09), b.cfg, models)
