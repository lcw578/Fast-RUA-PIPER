"""Check the help visible inside PiPER Python cells without opening a robot session."""

import inspect
import re
import sys

import pytest

pytestmark = pytest.mark.skipif(sys.version_info < (3, 11), reason="Harness environment only")


@pytest.fixture(scope="module")
def query_help(tmp_path_factory):
    from rua_harness.kernel.host import Kernel
    from rua_harness.real.piper.session import PiPERSession

    def unexpected_call(name, args, kwargs):
        pytest.fail(f"Reading help dispatched {name}")

    kernel = Kernel(tmp_path_factory.mktemp("help") / "workspace", unexpected_call, proxy=PiPERSession.proxy)

    def query(expression):
        result = kernel.run(f"help({expression})")
        assert not result.error and not result.calls, result
        return result.output

    try:
        yield query
    finally:
        kernel.close()


def test_help_overview_describes_properties_without_reading_them(query_help):
    from rua_harness.real.franka.robolab_proxy import Robot as FrankaRobot
    from rua_harness.real.piper.host import COMMANDS, READS
    from rua_harness.runtime.card import system_prompt

    overview = query_help("robot")
    rows = dict(re.findall(r"^  \.(\w+)(.*)$", overview, re.M))
    expected = {name for name in dir(FrankaRobot) if not name.startswith("_")}
    documented = set(re.findall(r"robot\.(\w+)", system_prompt("piper")))
    assert len(rows) == 16
    assert set(rows) == documented == expected == READS | set(COMMANDS)
    assert rows["task"].startswith("  ") and ".instruction" in rows["task"] and ".start" in rows["task"]
    assert rows["things"].startswith("  ") and "Thing" in rows["things"]
    assert ".steps_left" in rows["task"] and "simulated time" not in overview


@pytest.mark.parametrize("name,terms", [
    ("goto", ("Move", "endpoint", "NotExecuted", ".dropped", ".notes")),
    ("gripper", ("Grip", "0.1 m", ".width_m", ".goal", ".opening", ".holding", ".steps_left")),
    ("home", ("Homing", "joint", ".arms", ".ok", ".steps_left")),
    ("wait", ("Waited", "1/15", "400", "snapshot")),
    ("state", ("Status", ".width_m", ".goal", ".holding", ".joints")),
    ("look", ("Picture", "masks", "refresh", "frame")),
    ("find", ("Mask", "SAM3", "labels", "box")),
    ("measure", ("Thing", ".found", ".why_missing", ".center")),
    ("to_world", ("Spot", "depth", ".xyz", "None", ".warning")),
    ("to_pixel", ("(x, y)", "None")),
    ("image", ("RGB", "uint8", "(H, W, 3)")),
    ("depth", ("float32", "metres", "(H, W)")),
    ("camera", ("CameraInfo", ".center_px", ".position", ".rotation")),
])
def test_method_help_reports_public_signature_and_result(query_help, name, terms):
    from rua_harness.real.piper.host import PiPERHost
    from rua_harness.real.piper.proxy import Robot as PiPERRobot
    from rua_harness.robot.proxy import Robot as DualRobot

    reference = DualRobot
    if name == "depth":
        reference = PiPERHost
    elif name == "goto":
        reference = PiPERRobot
    signature = inspect.signature(getattr(reference, name))
    public = signature.replace(parameters=list(signature.parameters.values())[1:])
    header, description = query_help(f"robot.{name}").split("\n", 1)
    assert header == name + str(public)
    for term in terms:
        assert term in description
    for obsolete in ("8.9 cm", "0..1", "raises Blocked", "raises Dropped", "simulated time"):
        assert obsolete not in description


def test_goto_help_matches_vertical_grasp_and_preview_limits(query_help):
    detail = " ".join(query_help("robot.goto").split())
    assert re.search(r"yaw 0 [^.]*along y[^.]*yaw 90 [^.]*along x", detail)
    assert "0.01 rad/s" in detail and "collision" in detail
    assert "contact=True" in detail and "gentle=True does not slow" in detail


def test_piper_docs_preserve_dual_arm_arguments():
    from rua_harness.real.piper.proxy import Robot
    from rua_harness.robot.proxy import Robot as DualRobot

    def capture(name, args, kwargs):
        return name, args, kwargs

    piper, original = Robot(capture), DualRobot(capture)
    for name, member in vars(DualRobot).items():
        if name.startswith("_"):
            continue
        if isinstance(member, property):
            assert getattr(piper, name) == getattr(original, name)
            continue
        method = getattr(original, name)
        # Distinct values make dropped or swapped optional arguments visible at dispatch.
        options = {key: key for key in inspect.signature(method).parameters}
        assert getattr(piper, name)(**options) == method(**options), name


def test_arc_help_describes_a_dual_arm_waypoint_move(query_help):
    desc = query_help("robot.arc")
    assert desc.startswith("arc(arm, center, angle, *, axis='z', grip=None, dry_run=False)")
    for term in ("Move", "180", "waypoint", "counter-clockwise", ".steps_left", "collision"):
        assert term in desc
