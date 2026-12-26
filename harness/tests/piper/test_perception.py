"""Use the real Kernel, RGB-D scene and calibrated synthetic rig, with local segmentation."""
import sys

import numpy as np
import pytest

pytestmark = pytest.mark.skipif(sys.version_info < (3, 11), reason="Harness environment only")


@pytest.fixture
def session(monkeypatch):
    from rua_harness.real.piper.client import ObserverClient
    from rua_harness.real.piper.session import PiPERSession
    from rua_harness.vision.sam3_client import Sam3Client, Segment

    def segment(self, image, *, text=None, **prompt):
        assert image.dtype == np.uint8 and image.shape == (400, 640, 3)
        red = image[:, :, 0] == 222
        blue = image[:, :, 0] == 33
        masks = [red]
        if text == "block":
            masks.append(blue)
        elif text == "blue":
            masks = [blue]
        elif text == "border":
            red[:190, 250:270] = True
        elif text == "missing":
            return []
        return [Segment(mask, .95, (0, 0, 0, 0), int(mask.sum())) for mask in masks]

    monkeypatch.setattr(Sam3Client, "health", lambda self: {"ok": True})
    monkeypatch.setattr(Sam3Client, "segment", segment)
    with ObserverClient(demo=True) as source:
        s = PiPERSession(source, sam3=True)
        s.open(None, None, lambda *args: None)
        try:
            yield s
        finally:
            s.close()


def test_kernel_pinned_masks_and_depth(session, tmp_path):
    from rua_harness.kernel.host import Kernel

    pictures = []
    host = session.host
    host.attach = lambda kind, image, note: pictures.append(image)
    first = host.meta["frame_id"]
    kernel = Kernel(tmp_path / "workspace", session.dispatch, proxy=session.proxy)
    try:
        result = kernel.run("""
assert robot.task.instruction and robot.things == []
d = robot.depth()
assert d.shape == (400,640) and d.dtype == np.float32
d[:] = 0
assert robot.depth().any()
m = robot.find('head','red')[0]
t = robot.measure(m, cams=['head'])
assert t.found and t.views == ['head']
assert not t.warning, t.warning
assert np.allclose(t.center, (-.089,.08,.048), atol=.003), t
assert robot.measure(t).id == t.id
robot.look(masks=t)
""")
        assert result.error is None, result
        assert first == host.meta["frame_id"]
        assert np.any(pictures[0] != host.image())
        result = kernel.run("""
assert robot.things[0].id == t.id
robot.look()
assert robot.things[0].id == t.id and robot.things[0].masks
assert robot.measure(m).found
robot.look(masks=t)
robot.look(masks=m)
again = robot.measure(t)
assert again.id == t.id and again.found and again.frame_ids != t.frame_ids
try:
    robot.goto('right', (0,0,0))
except NotExecuted:
    pass
else:
    raise AssertionError('motion')
""")
        assert result.error is None, result
        assert first != host.meta["frame_id"] and len(pictures) == 4
    finally:
        kernel.close()


def test_text_and_explicit_targets(session):
    call = session.dispatch
    t = call("measure", ("red",), {})
    assert t.found and len(t.views) == 3 and set(t.frame_ids.values()) == {session.host.meta["frame_id"]}
    assert t.center == pytest.approx((-.089, .08, .048), abs=.003)
    mask = call("find", ("head", "red"), {})[0]
    by_pixel = call("measure", (("head", mask.centroid),), {"cams": ["head"]})
    assert by_pixel.center == pytest.approx(t.center, abs=.003)
    other = call("find", ("left_wrist", "blue"), {})[0]
    combined = call("measure", ([mask, other],), {})
    assert combined.found and set(combined.views) == {"head", "left_wrist"}
    assert len(call("things", (), {})) == 3


def test_point_prompt_keeps_the_stock_sam3_score_result(session, monkeypatch):
    from rua_harness.vision.rgbd import DepthScene
    from rua_harness.vision.sam3_client import Segment

    mask = np.zeros((400, 640), dtype=bool)
    mask[180:200, 250:270] = True
    result = Segment(mask, .2, (250, 180, 269, 199), int(mask.sum()))
    monkeypatch.setattr(DepthScene, "segment", lambda self, view, **prompt: [result])

    found = session.host.scene.segment(session.host.cameras.views["head"], points=[(260, 190)])

    assert found == [result]


def test_shared_measurement_keeps_candidate_and_depth_semantics(session):
    call = session.dispatch
    choices = call("find", ("head", "block"), {})
    assert len(choices) == 2
    block, border, missing = (call("measure", (target,), {}) for target in ("block", "border", "missing"))
    assert block.found and any("other" in note.lower() for note in block.notes)
    assert border.found
    assert not missing.found and missing.center_xyz is None and missing.why_missing
    assert call("find", ("head",), {"at": (-1, 0)})
    known_before = len(call("things", (), {}))
    session.host.cameras.depth_views["head"].depth = np.zeros((400, 640), np.float32)
    assert not call("measure", (choices[0],), {"cams": ["head"]}).found
    assert len(call("things", (), {})) == known_before


def test_measurement_diagnostics_and_view_selection(session):
    call = session.dispatch
    m = call("find", ("head", "red"), {})[0]
    # Shared DepthScene keeps the supplied mask as its first candidate even when cams
    # names only additional views.
    assert call("measure", (m,), {"cams": ["left_wrist"]}).found
    obj = call("measure", ("red",), {})
    from rua_harness.real.piper.evaluation import measurements
    entry = next(row for row in measurements(session.host) if row["id"] == obj.id)
    assert entry["warning"] is None and obj.warning is None
    assert entry["frame_id"] == session.host.meta["frame_id"]
    assert entry["center_m"] == obj.center and len(entry["views"]) == 3
    assert entry["views"] == obj.views
    assert "max_surface_gap_mm" not in entry
    call("look", (), {})
    old = next(row for row in measurements(session.host) if row["id"] == obj.id)
    assert old["frame_id"] == entry["frame_id"] and not old["current"]
    assert old["frame_id"] != session.host.meta["frame_id"]


def test_object_moves_disappears_and_returns(session, monkeypatch):
    from rua_harness.real.piper.evaluation import measurements

    host = session.host
    original = host.scene.measure("red", cams="head")
    assert original.found
    host.refresh()
    view = host.cameras.depth_views["head"]
    view.image = np.roll(view.image, 70, axis=1)
    view.depth = np.roll(view.depth, 70, axis=1)
    moved = host.scene.measure(original, cams="head")
    assert moved.found and moved.id == original.id
    assert abs(moved.center[0] - original.center[0]) > .04
    assert any("moved" in note for note in moved.notes)
    host.refresh()
    with monkeypatch.context() as disabled:
        disabled.setattr(host.scene, "segment", lambda *a, **kw: [])
        lost = host.scene.measure(original, cams="head")
    assert not lost.found and lost.id == 0 and lost.why_missing
    assert host.things()[0].found and host.things()[0].id == original.id
    item = next(row for row in measurements(host) if row["id"] == original.id)
    assert item["found"] and item["center_m"] == moved.center and not item["current"]
    host.refresh()
    recovered = host.scene.measure(lost, cams="head")
    assert recovered.found and recovered.id != original.id
    assert recovered.center == pytest.approx(original.center, abs=.003)
    assert len(host.things()) == 2
    assert next(row for row in measurements(host) if row["id"] == recovered.id)["current"]


def test_motion_overlay_and_hand_association(session, monkeypatch):
    from copy import deepcopy

    source = session.host.source
    feedback = deepcopy(session.host.meta)
    session.close()
    arm = feedback["arms"]["right"]

    def control(name, args=(), kwargs=None):
        if name == "state":
            return feedback
        assert name == "gripper"
        closed = args[1] == "close"
        feedback["arms"][args[0]]["holding"] = closed
        return dict(arm=args[0], opening=.3 if closed else 1., width_m=.03 if closed else .1,
                    goal=0 if closed else 1, holding=closed)

    monkeypatch.setattr(source, "robot", True)
    monkeypatch.setattr(source, "call", control)
    session.open(None, None, lambda *args: None)
    host = session.host
    obj = host.scene.measure("red", cams="head")
    first = host.meta["frame_id"]
    tcp = np.asarray(arm["tcp"])
    tcp[:3, 3] = obj.center
    arm.update(tcp=tcp.tolist(), holding=False)
    host.state()
    session.dispatch("gripper", ("right", "close"), {})
    assert host.scene.by_hand == {obj.id: "right"}
    session.dispatch("look", (), dict(masks=obj, marks=[("world", obj.center, "old")]))
    assert host.meta["frame_id"] == first
    session.dispatch("find", ("head", "red"), {})
    assert host.meta["frame_id"] != first
    second = host.meta["frame_id"]
    session.dispatch("gripper", ("left", "open"), {})
    assert host.scene.by_hand == {obj.id: "right"}
    tcp[0, 3] += .05
    arm["tcp"] = tcp.tolist()
    session.dispatch("gripper", ("right", "open"), {})
    assert not host.scene.carried
    assert host.scene._place(obj.id, host.scene.records[obj.id])[0] == pytest.approx(obj.center[0] + .05)
    assert session.dispatch("measure", (obj,), dict(cams="head")).found
    assert host.meta["frame_id"] != second


@pytest.mark.parametrize("motion", ["goto", "arc"])
def test_motion_with_grip_carries_then_releases_at_departure(session, monkeypatch, motion):
    from copy import deepcopy
    from rua_harness.real.piper.host import PiPERHost

    source = session.host.source
    feedback = deepcopy(session.host.meta)
    left = feedback["arms"]["left"]
    left.update(holding=False)
    monkeypatch.setattr(source, "robot", True)

    def control(name, args=(), kwargs=None):
        if name == "state":
            return deepcopy(feedback)
        assert name == motion
        if kwargs.get("grip") is not None:
            left["holding"] = kwargs["grip"] == "close"
        left["tcp"][0][3] += .04
        at = np.asarray(left["tcp"])[:3, 3].tolist()
        return dict(arm="left", reached=True, moved=True, at=at, target=at,
                    angles=[0]*3, target_angles=[0]*3)

    monkeypatch.setattr(source, "call", control)
    host = PiPERHost(source, "transport", None, sam3=True)
    try:
        obj = host.scene.measure("red", cams="head")
        tcp = np.asarray(left["tcp"])
        tcp[:3, 3] = obj.center
        left["tcp"] = tcp.tolist()
        rec = host.scene.records[obj.id]
        for grip, offset in [("close", .04), (None, .08), ("open", .08)]:
            if motion == "goto":
                host.dispatch(motion, ("left",), dict(by=(.04, 0, 0), grip=grip))
            else:
                host.dispatch(motion, ("left", obj.center, 10), dict(axis="z", grip=grip))
            assert host.scene._place(obj.id, rec)[0] == pytest.approx(obj.center[0] + offset)
        assert not host.scene.carried
    finally:
        host.close()


def test_disabled_does_not_contact_sam(monkeypatch):
    from rua_harness.kernel.host import CallFailed
    from rua_harness.real.piper.client import ObserverClient
    from rua_harness.real.piper.session import PiPERSession
    from rua_harness.vision.sam3_client import Sam3Client

    monkeypatch.setattr(Sam3Client, "__init__", lambda *args, **kw: pytest.fail("SAM3 client created"))
    with ObserverClient(demo=True) as source:
        s = PiPERSession(source)
        s.open(None, None, None)
        try:
            assert s.dispatch("depth", (), {}).shape == (400, 640)
            for name in ("find", "measure"):
                with pytest.raises(CallFailed, match="SAM3"):
                    s.dispatch(name, ("red",), {})
        finally:
            s.close()
