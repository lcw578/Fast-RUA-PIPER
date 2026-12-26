"""Harness side. Run with harness/requirements.txt in Python 3.11."""

import os
import sys

import numpy as np
import pytest

from rua_harness.real.piper.client import ObserverClient

pytestmark = pytest.mark.skipif(sys.version_info < (3, 11), reason="Harness tests run in Python 3.11")


@pytest.mark.parametrize("name,minimum", [("arc", 2000/15), ("wait", 400/15)])
def test_long_calls_allow_the_action_budget_and_restore_timeout(name, minimum, monkeypatch):
    import socket
    from rua_harness.real.piper import client

    source = ObserverClient(config="unused", robot=True, timeout=1.)
    parent, child = socket.socketpair()
    with parent, child, parent.makefile("rb") as stream:
        source.sock, source.stream = parent, stream
        parent.settimeout(14.)

        def reply(stream):
            assert parent.gettimeout() > minimum
            return {"result": {}}

        monkeypatch.setattr(client, "read_meta", reply)
        source.call(name)
        assert parent.gettimeout() == 14.


@pytest.fixture(scope="module")
def demo():
    with ObserverClient(demo=True) as c:
        return c.fetch()



def test_raw_driver_feedback_uses_ros_scale_without_overwriting_width(demo):
    from copy import deepcopy

    from rua_harness.real.piper.controller import PiPERController

    meta = deepcopy(demo[0])
    meta["mode"] = "ros"
    meta["arms"]["left"]["width_m"] = .0996
    meta["arms"]["right"]["width_m"] = .1047
    status = PiPERController(meta).get_state()
    assert status.left.gripper == pytest.approx(.996)
    assert status.right.gripper == 1 and status.right.width_m == .1047
    assert status.left.goal is None


def test_camera_frame_and_live_state_are_independent(demo, tmp_path):
    from copy import deepcopy

    from rua_harness.real.piper.evaluation import evidence
    from rua_harness.real.piper.host import PiPERHost

    class Source:
        robot = True
        arms_only = False

        def fetch(self):
            return demo

        def call(self, name):
            assert name == "state"
            return feedback

    feedback = deepcopy(demo[0])
    feedback.update(mode="ros", read_only=True, operator_verified=True, frame_id="live")
    host = PiPERHost(Source(), "test", None)
    pixel = host.to_pixel(host.state().left.at, "head")
    feedback["arms"]["left"]["tcp"][0][3] += .035
    assert host.to_pixel(host.state().left.at, "head") != pixel
    report = evidence(host, tmp_path, [])
    assert report["projections"]["head"]["left TCP"] == pixel
    assert report["frame_id"] != feedback["frame_id"]


@pytest.mark.parametrize("first_read", ["image", "depth", "camera", "to_world", "to_pixel", "look"])
def test_motion_refreshes_once_before_next_visual_read(demo, first_read):
    from copy import deepcopy
    from rua_harness.kernel.host import CallFailed
    from rua_harness.real.piper.host import PiPERHost

    class Source:
        robot = True
        count = 0

        def fetch(self):
            self.count += 1
            meta, arrays = deepcopy(demo)
            meta["frame_id"] = str(self.count)
            arrays["head"][0][0, 0] = self.count
            arrays["head"][1][0, 0] = self.count
            return meta, arrays

        def call(self, name, args=(), kwargs=None):
            if name == "state":
                return demo[0]
            if name == "wait":
                return dict(steps=1)
            if name == "home":
                return dict(arms={"left": (0, 0)})
            if name == "gripper":
                raise CallFailed("RobotError", "command sent, arrival unconfirmed")
            preview = kwargs.get("dry_run", False)
            return dict(arm="left", reached=True, moved=not preview, dry_run=preview,
                        target=[0]*3, target_angles=[0]*3, at=[0]*3, angles=[0]*3)

    source = Source()
    host = PiPERHost(source, "test", lambda *args: None)
    host.dispatch("goto", ("left",), dict(dry_run=True))
    host.dispatch("wait", (1,), {})
    assert source.count == 1
    assert host.image()[0, 0, 0] == 2
    host.dispatch("goto", ("left",), {})
    host.state()
    assert source.count == 2
    args = {"to_pixel": ((0, 0, 0),), "to_world": ("head", (320, 200))}
    host.dispatch(first_read, args.get(first_read, ()), {})
    assert source.count == 3 and host.image()[0, 0, 0] == host.depth()[0, 0] == 3
    host.dispatch("home", (), {})
    assert host.depth()[0, 0] == 4
    with pytest.raises(CallFailed):
        host.dispatch("gripper", ("left", "close"), {})
    assert host.image()[0, 0, 0] == 5


def test_tool_axes_not_simulator_yaw(demo):
    from rua_harness.real.piper.controller import PiPERController
    from rua_harness.real.piper.frames import tool_angles
    from rua_harness.robot.results import Status

    # Native +Z aims forwards, +Y points left.
    forward = np.array([[0, 0, 1, 0], [0, 1, 0, 0], [-1, 0, 0, 0], [0, 0, 0, 1]])
    assert tool_angles(forward) == (0, 0, 0)
    assert tool_angles(np.diag([-1, 1, -1, 1])) == (90, 0, 0)
    assert tool_angles(np.array([[0, -1, 0, 0], [-1, 0, 0, 0], [0, 0, -1, 0], [0, 0, 0, 1]])) == (90, 90, 0)
    s = PiPERController(demo[0]).get_state()
    assert isinstance(s, Status)
    assert s.left.at == pytest.approx((-0.11, -0.045, 0.14))
    assert s.left.gripper is None and s.right.holding is None
    assert s.left.width_m > 0 and "unknown" in str(s)
    assert s.left.home_dist_m is None and s.left.goal is None


def test_native_three_views_and_pair(demo):
    from rua_harness.real.piper.cameras import PiPERCameras
    from rua_harness.robot.results import Spot
    from rua_harness.vision.rgbd import DepthView

    cams = PiPERCameras(*demo)
    for name in ("head", "left_wrist", "right_wrist"):
        assert isinstance(cams.views[name], DepthView)
        assert cams.to_pixel((0, 0, 0), name) == pytest.approx((320, 200))
        s = cams.to_world(name, (320, 200))
        assert isinstance(s, Spot) and s.xyz == pytest.approx((0, 0, 0), abs=0.001)
    assert cams.to_world("head", (320, 200), z=0.04).xyz[2] == 0.04
    assert cams.to_world("head", (320, 200), pair=("left_wrist", (320, 200))).xyz == (0, 0, 0)
    assert cams.to_pixel((0, 0, 5)) is None
    from rua_harness.vision.rgbd import spot
    assert cams.to_world("head", (320, 200), pair=("left_wrist", (320, 200)), z=0.04) == spot(
        cams.views, "head", (320, 200), pair=("left_wrist", (320, 200)), z=0.04,
        check_cam=lambda name: name,
    )
    assert cams.to_world("head", (-1, 200), z=0) == spot(cams.views, "head", (-1, 200), z=0)
    assert cams.to_world("head", (320, 200), pair=("left_wrist", (800, 200))) == spot(
        cams.views, "head", (320, 200), pair=("left_wrist", (800, 200)), check_cam=lambda name: name,
    )


def test_invalid_center_depth_and_independent_depth_pose(demo):
    from copy import deepcopy

    from rua_harness.real.piper.cameras import PiPERCameras
    from rua_harness.vision.rgbd import spot

    meta, arrays = deepcopy(demo)
    meta["cameras"]["left_wrist"]["world_depth"][0][3] += 0.02
    arrays["head"][1][200, 320] = 0
    cams = PiPERCameras(meta, arrays)
    expected = spot(cams.depth_views, "head", (320, 200))
    assert expected.xyz is not None
    assert cams.to_world("head", (320, 200)).xyz == expected.xyz
    assert cams.to_world("left_wrist", (320, 200)).xyz[0] == pytest.approx(0.02, abs=0.001)
    assert cams.to_pixel((0, 0, 0), "left_wrist") == pytest.approx((320, 200))


def test_poor_pair_result_is_returned_from_shared_spot(demo, monkeypatch):
    from rua_harness.real import piper
    from rua_harness.real.piper.cameras import PiPERCameras
    from rua_harness.robot.results import Spot

    cams = PiPERCameras(*demo)
    expected = Spot((0.1, 0.2, 0.3), "head", (320, 200), "two views",
                    gap_mm=6.0, angle_deg=2.0, warning="poor ray pair")
    monkeypatch.setattr(piper.cameras, "spot", lambda *args, **kwargs: expected)

    actual = cams.to_world("head", (320, 200), pair=("left_wrist", (320, 200)))

    assert actual is expected


def test_distortion_rectifies_both_images(demo):
    from copy import deepcopy

    import cv2

    from rua_harness.real.piper.cameras import PiPERCameras

    meta, arrays = deepcopy(demo)
    h = meta["cameras"]["head"]
    h["d"] = [0.15, 0, 0, 0, 0]
    k = np.array(h["k"])
    x, y = cv2.initUndistortRectifyMap(k, np.array(h["d"]), None, k, (640, 400), cv2.CV_32FC1)
    a, b = round(float(y[100, 100])), round(float(x[100, 100]))
    arrays["head"][0][a, b] = [255, 0, 0]
    arrays["head"][1][a, b] = 4
    view = PiPERCameras(meta, arrays).views["head"]
    assert view.depth[100, 100] == 4 and view.image[100, 100, 0] > arrays["head"][0][100, 100, 0]


def test_dual_proxy_and_persistent_kernel(tmp_path):
    import inspect

    from rua_harness.kernel.host import Kernel
    from rua_harness.real.piper.proxy import Robot
    from rua_harness.real.piper.session import PiPERSession
    from rua_harness.robot.proxy import Robot as Original
    from rua_harness.runtime.session import Session

    for name in vars(Original):
        if not name.startswith("_"):
            original = getattr(Original, name)
            if isinstance(original, property):
                assert isinstance(getattr(Robot, name), property)
            else:
                expected = inspect.signature(original)
                actual = inspect.signature(getattr(Robot, name))
                if name == "goto":
                    expected = expected.replace(parameters=[
                        parameter.replace(default="joint") if parameter.name == "path" else parameter
                        for parameter in expected.parameters.values()
                    ])
                assert expected == actual
    images = []
    with ObserverClient(demo=True) as c:
        session = PiPERSession(c)
        assert isinstance(session, Session)
        session.open(None, None, lambda *a: images.append(a))
        assert len(session.start_pictures()) == 3
        first = session.host.meta["frame_id"]
        kernel = Kernel(tmp_path / "workspace", session.dispatch, proxy=session.proxy)
        try:
            result = kernel.run("""
s = robot.state()
print(robot.task, s)
assert robot.things == []
assert s.left.holding is None and s.left.width_m > 0
assert robot.to_pixel(s.left) == robot.to_pixel(s.left.at)
img = robot.image()
img[:] = 0
assert robot.image().any()
a = robot.to_world('head', (320,200))
assert robot.camera().width == 640
""")
            assert result.error is None, result
            assert first == session.host.meta["frame_id"]
            result = kernel.run("""
assert robot.to_pixel(a) == (320.,200.) or np.allclose(robot.to_pixel(a), (320,200))
for f in [lambda: robot.goto('left',(0,0,0),dry_run=True),lambda: robot.arc('left',(0,0,0),5,dry_run=True), lambda: robot.home(),
          lambda: robot.gripper('right','open'),lambda: robot.wait(1)]:
    try:
        f()
    except NotExecuted:
        pass
    else:
        raise AssertionError('motion')
try:
    robot.find('head','cup')
except RobotError:
    pass
else:
    raise AssertionError('SAM')
robot.look('all', marks=[("world", a, "mark"), ("world", s.left, "TCP")], grid=True, tile=True)
""")
            assert result.error is None, result
            assert len(images) == 1 and images[0][1].shape[1] > 1900
            assert first != session.host.meta["frame_id"]
        finally:
            kernel.close()
            session.close()


def test_refresh_failure_invalidates_and_dispatch_rejects_unknown(demo):
    from rua_harness.kernel.host import CallFailed
    from rua_harness.real.piper.session import PiPERSession

    class Broken:
        calls = 0

        def fetch(self):
            self.calls += 1
            if self.calls > 1:
                raise TimeoutError("camera timeout")
            return demo

    s = PiPERSession(Broken())
    s.open(None, None, lambda *args: None)
    with pytest.raises(CallFailed):
        s.dispatch("__class__", (), {})
    with pytest.raises(CallFailed):
        s.dispatch("look", ("all",), {})
    with pytest.raises(CallFailed):
        s.dispatch("image", (), {})


def test_cli_native_and_replay(tmp_path):
    import json
    import subprocess
    from pathlib import Path

    from rua_harness.runtime.card import system_prompt

    script = Path(__file__).resolve().parents[3] / "examples/eval/eval_piper.sh"

    def run(*args, fail=False):
        result = subprocess.run(
            [str(script), "--data", str(tmp_path), *args],
            text=True,
            capture_output=True,
            timeout=25,
            env={**os.environ, "RUA_HARNESS_PYTHON": sys.executable},
        )
        if fail:
            assert result.returncode != 0
            return
        assert result.returncode == 0, (result.stderr, result.stdout)
        return json.loads(result.stdout)

    assert "PiPER" in system_prompt("piper")
    first = run(
        "--demo",
        "--check",
        "--samples",
        "3",
        "--cell",
        "pt=robot.to_world('head',(320,200))",
        "--cell",
        "print(pt.xyz); robot.look('all',tile=True)",
        "--landmark",
        "0",
        "0",
        "0",
    )
    assert first["ok"] and first["read_only"] and not first["calibration_verified"]
    assert first["samples"] == 3 and first["mode"] == "demo"
    root = Path(first["run"])
    assert (root / "overlay.png").is_file() and (root / "report.json").is_file()
    again = run("--replay", str(root / "frame.rua"), "--cell", "print(robot.state())")
    assert again["mode"] == "replay" and first["frame_id"] == again["frame_id"]
    run("--demo", "--cell", "robot.home()", fail=True)
    run("--replay", str(root / "frame.rua"), "--samples", "2", fail=True)


@pytest.fixture
def chessboard(demo):
    from copy import deepcopy

    meta, arrays = deepcopy(demo)
    for i, cam in enumerate(("head", "left_wrist")):
        v = meta["cameras"][cam]
        w = np.eye(4)
        w[0, 3] = i * 0.03
        v["world_rgb"] = v["world_depth"] = w.tolist()
        v["k"] = [[400, 0, 320], [0, 400, 200], [0, 0, 1]]
        rgb, depth = arrays[cam]
        depth[:] = 0.4
        rgb[:] = 180
        for y in range(9):
            for x in range(12):
                rgb[110 + 20 * y : 130 + 20 * y, 200 + 20 * x : 220 + 20 * x] = 255 * ((x + y) % 2)
    return meta, arrays


def test_board_reports_missing_cameras_and_world_offset(chessboard):
    from rua_harness.real.piper.board import inspect_board
    from rua_harness.real.piper.cameras import PiPERCameras

    result, img = inspect_board(PiPERCameras(*chessboard), 11, 8, 20)
    assert img.shape[1] > 1900
    assert not result["views"]["right_wrist"]["detected"]
    stat = result["pairs"]["head-left_wrist"]
    assert stat["valid"] == 88
    assert stat["median_mm"] == pytest.approx(30, abs=0.3)
    assert stat["pnp_center_mm"] == pytest.approx(30, abs=0.3)
    assert not result["all_visible"]


def test_board_preserves_raw_tail_and_separates_holes_from_bad_depth(chessboard):
    from rua_harness.real.piper.board import inspect_board
    from rua_harness.real.piper.cameras import PiPERCameras

    meta, arrays = chessboard
    depth = arrays["left_wrist"][1]
    depth[125:135, :] = 0.8  # One row has a plausible return from behind the board.
    depth[145:155, :] = 0
    result, _ = inspect_board(PiPERCameras(meta, arrays), 11, 8, 20)
    pair = result["pairs"]["head-left_wrist"]
    assert pair["valid"] == 77 and pair["p95_mm"] > 390
    assert len(result["views"]["left_wrist"]["depth_outlier_indices"]) == 11
    assert result["views"]["head"]["depth_outlier_indices"] == []
    assert pair["screened"]["valid"] == 66
    assert pair["screened"]["p95_mm"] == pytest.approx(30, abs=0.3)


def test_board_does_not_invent_statistics_for_empty_subset(chessboard):
    from rua_harness.real.piper.board import inspect_board
    from rua_harness.real.piper.cameras import PiPERCameras

    meta, arrays = chessboard
    arrays["left_wrist"][1][:] = 0.8
    result, _ = inspect_board(PiPERCameras(meta, arrays), 11, 8, 20)
    pair = result["pairs"]["head-left_wrist"]
    assert pair["valid"] == 88 and pair["median_mm"] > 390
    assert pair["screened"] == {"valid": 0}


def test_piper_session_is_observation_only(demo):
    from rua_harness.kernel.host import CallFailed
    from rua_harness.real.piper.host import PiPERHost

    host = PiPERHost(type("Source", (), {"fetch": lambda self: demo})(), "test", None)
    assert host.state().left.width_m > 0
    for name in ("goto", "arc", "home", "gripper", "wait"):
        with pytest.raises(CallFailed) as error:
            host.dispatch(name, (), {})
        assert error.value.kind == "NotExecuted"
    with pytest.raises(CallFailed) as unknown:
        host.dispatch("unknown", (), {})
    assert unknown.value.kind == "RobotError"


def test_projection_and_pixel_bounds_agree(demo):
    from rua_harness.real.piper.cameras import PiPERCameras

    c = PiPERCameras(*demo)
    view = c.views["head"]
    pt = view.back_project(np.array([-0.75]), np.array([140]), np.array([0.5]))[0]
    assert c.to_pixel(pt) is None


def test_projection_keeps_camera_valid_edge_pixels(demo):
    from rua_harness.real.piper.cameras import PiPERCameras

    c = PiPERCameras(*demo)
    view = c.views["head"]
    for x in (-0.25, view.camera.width - 0.75):
        pt = view.back_project(np.array([x]), np.array([140]), np.array([0.5]))[0]
        assert c.to_pixel(pt) == pytest.approx((round(x, 1), 140))


def test_things_uses_the_shared_printable_collection(demo):
    from rua_harness.real.piper.host import PiPERHost
    from rua_harness.robot.results import ThingList

    host = PiPERHost(type("Source", (), {"fetch": lambda self: demo})(), "test", None)

    assert isinstance(host.things(), ThingList)
