"""Offline tool-call episodes through the real PiPER sandbox and a simulated loopback service."""
import base64
import json
import sys

import numpy as np
import pytest

pytestmark = pytest.mark.skipif(sys.version_info < (3, 11), reason="Harness environment only")


@pytest.fixture
def loopback(monkeypatch):
    import cv2
    import httpx

    from rua_harness.real.piper.cloud_probe import MODEL
    from rua_harness.vision.sam3_client import image_id

    monkeypatch.setenv("OPENAI_API_KEY", "never-use-this")
    monkeypatch.setenv("RUA_HARNESS_API_BASE", "http://unused.invalid")
    replies, requests, masks = [], [], {}

    def serve(self, request):
        assert request.url.host == "127.0.0.1"
        path = request.url.path
        if path == "/health":
            if request.url.port == 48710:
                return httpx.Response(200, json={"ready": True, "model": MODEL})
            return httpx.Response(200, json={"ok": True})
        if path == "/v1/models":
            return httpx.Response(200, json={"data": [{"id": MODEL}]})
        body = json.loads(request.content)
        if path == "/image":
            assert set(body) == {"shape", "rgb_b64"}
            rgb = np.frombuffer(base64.b64decode(body["rgb_b64"]), np.uint8).reshape(400, 640, 3)
            key = image_id(rgb)
            mask = (rgb[:, :, 0] == 222).astype(np.uint8) * 255
            masks[key] = base64.b64encode(cv2.imencode(".png", mask)[1]).decode()
            return httpx.Response(200, json={"image_id": key})
        if path == "/segment":
            return httpx.Response(200, json={"masks": [
                dict(png_b64=masks[body["image_id"]], score=.95, box=[1, 1, 2, 2])]})
        assert path == "/v1/chat/completions" and request.url.port == 48710
        assert "never-use-this" not in request.headers["authorization"]
        requests.append(body)
        name, args = replies.pop(0)
        call = dict(id=f"tc_{len(requests)}", type="function", function=dict(name=name, arguments=json.dumps(args)))
        return httpx.Response(200, json={"choices": [
            dict(message=dict(role="assistant", content="", tool_calls=[call]), finish_reason="tool_calls")]})

    monkeypatch.setattr(httpx.HTTPTransport, "handle_request", serve)
    return replies, requests


@pytest.fixture
def task(loopback, monkeypatch, tmp_path, request):
    """Run model tasks against in-memory arm feedback, read-only by default."""
    from rua_harness.real.piper import evaluation
    from rua_harness.real.piper.client import ObserverClient

    preview = getattr(request, "param", True)
    with ObserverClient(demo=True) as demo:
        meta, arrays = demo.fetch()
    meta.update(mode="ros", operator_verified=True, read_only=preview)
    for arm in meta["arms"].values():
        arm["joint_velocities_rad_s"] = [0.]*6

    class MemoryRobot:
        robot = True
        read_only = preview
        arms_only = False
        count = 0

        def fetch(self):
            self.count += 1
            return dict(meta, frame_id=str(self.count)), arrays

        def call(self, name, args=(), kwargs=None):
            if name == "state":
                return meta
            feedback = {s: dict(arm, joint_velocities_rad_s=[-.009]*6) for s, arm in meta["arms"].items()}
            if name in ("goto", "arc"):
                assert kwargs["dry_run"] == preview
                return dict(arm=args[0], moved=not preview, dry_run=preview, reached=True,
                            steps=0 if preview else 3, target=[0]*3, at=[0]*3, angles=[0]*3, target_angles=[0]*3,
                            **({} if preview else dict(feedback=feedback)))
            assert not preview
            if name == "gripper":
                return dict(arm=args[0], opening=1., width_m=.1, holding=False, goal=1., steps=2, feedback=feedback)
            if name == "wait":
                return dict(steps=args[0], feedback=feedback)
            assert name == "home"
            return dict(arms={"right": (0, 0)}, steps=5, feedback=feedback)

    source = MemoryRobot()
    def connect(**options):
        assert options["robot"] and not options["arms_only"]
        return source

    monkeypatch.setattr(evaluation, "ObserverClient", connect)
    monkeypatch.setattr(evaluation, "selected_profile", lambda path: None)
    monkeypatch.setattr(sys, "argv", ["piper", "--robot", "--with-cameras", "--sam3", "--data",
                                     str(tmp_path), "--task", "Test both arms"])
    return (*loopback, source)


def test_model_can_keep_using_same_kernel_after_overlay(task, tmp_path):
    from rua_harness.real.piper.evaluation import main
    from rua_harness.runtime.episode import TOOLS

    replies, requests, source = task
    replies.extend([
        ("python", dict(code='m=robot.find("head","red cube")[0]\nt=robot.measure(m,cams=["head"])\nprint(t)')),
        ("python", dict(code='robot.look("head",masks=t)')),
        ("python", dict(code='print("persisted", t.found)')),
        ("finish", dict(status="done", summary="Inspect the red cube.")),
    ])
    assert main() == 0
    run, = [p.parent for p in tmp_path.rglob("result.json")]
    result = json.loads((run / "result.json").read_text())
    assert result["success"] is None and result["read_only"] and result["end"] == "finish"
    assert result["robot_calls"] == {"find": 1, "measure": 1, "look": 1}
    assert len(requests) == 4 and len(list((run / "pictures").glob("*.jpg"))) == 4
    for request in requests:
        tools = {t["function"]["name"]: t["function"] for t in request["tools"]}
        assert set(tools) == {"python", "finish"}
        statuses = tools["finish"]["parameters"]["properties"]["status"]["enum"]
        assert set(statuses) == {"no_budget", "keep_partial", "stuck", "done"}
    shared = next(t["function"] for t in TOOLS if t["function"]["name"] == "finish")
    assert "done" not in shared["parameters"]["properties"]["status"]["enum"]
    assert "image_url" in str(requests[2]["messages"][-1])
    assert "persisted True" in str(requests[3]["messages"][-1])
    report, = [json.loads(p.read_text()) for p in tmp_path.rglob("report.json")]
    assert report["measurements"][0]["frame_id"] == report["frame_id"]
    assert report["ok"] and report["calibration_verified"] and source.count == 1
    assert report["finish"] == result["finish"] == {"status": "done", "summary": "Inspect the red cube."}


@pytest.mark.parametrize("task", [False], indirect=True)
def test_locked_motion_ends_episode_and_preserves_feedback(task, tmp_path):
    from rua_harness.kernel.host import CallFailed
    from rua_harness.real.piper.evaluation import main

    replies, requests, source = task
    call = source.call

    def failed(name, *args, **kwargs):
        if name != "goto":
            return call(name, *args, **kwargs)
        error = CallFailed("RobotError", "right Move P arrival unconfirmed")
        error.locked = True
        error.feedback = call("state")["arms"]
        raise error

    source.call = failed
    replies.extend([("python", dict(code='robot.goto("right", by=(0,0,.02))')),
                    ("finish", dict(status="done", summary="Should never run"))])
    assert main() == 2
    assert len(requests) == 1
    report, = [json.loads(p.read_text()) for p in tmp_path.rglob("report.json")]
    assert report["end"] == "motion_fault" and "arrival unconfirmed" in report["error"]
    states, = tmp_path.rglob("states.jsonl")
    assert json.loads(states.read_text().splitlines()[-1])["arms"]["right"]["joints"]
    assert (states.parent.parent / "head.png").exists() and source.count == 2


def test_no_false_success_without_robot_calls(task, tmp_path):
    from rua_harness.real.piper.evaluation import main

    replies, _, _ = task
    replies.extend([("python", dict(code="print('no action')")), ("finish", dict(status="done", summary="I moved it."))])
    assert main() == 2
    report, = [json.loads(p.read_text()) for p in tmp_path.rglob("report.json")]
    assert not report["ok"] and not report["robot_calls"]


@pytest.mark.parametrize("task", [False, True], indirect=True, ids=["live", "preview"])
def test_model_task_through_native_dual_arm_proxy(task, tmp_path):
    from rua_harness.real.piper import evaluation

    replies, requests, source = task
    preview = source.read_only
    code = """
assert robot.task.instruction == "Test both arms"
initial = robot.state()
assert initial.right.at
assert robot.task.step_limit == initial.steps_left == 2000
assert robot.goto("right", by=(0,0,.02), dry_run=PREVIEW).ok
a = robot.arc("right", (.2, -.4, .1), 12, axis="-z", dry_run=PREVIEW)
assert a.ok and a.steps_left == (2000 if PREVIEW else 1994)
assert robot.task.steps_left == robot.state().steps_left == a.steps_left
""".replace("PREVIEW", str(preview))
    if not preview:
        code += """
assert robot.gripper("right","open").width_m == .1
assert robot.wait(15).step_s == 1/15
assert robot.home("right").ok
assert robot.image().shape[:2] == robot.depth().shape
xy = robot.camera().center_px
pt = robot.to_world("head", xy)
assert robot.to_pixel(pt)
m = robot.find("head","red")[0]
t = robot.measure(m,cams=["head"])
assert t.found and robot.things[0].id == t.id
robot.look("all")
assert robot.measure(t,cams=["head"]).id == t.id
assert robot.task.step == robot.state().step == 28
"""
    replies.extend([("python", dict(code=code)), ("finish", dict(status="done", summary="Checked."))])
    assert evaluation.main() == 0
    report, = [json.loads(p.read_text()) for p in tmp_path.rglob("report.json")]
    result, = [json.loads(p.read_text()) for p in tmp_path.rglob("result.json")]
    assert report["ok"] and report["read_only"] is preview and report["calibration_verified"]
    log, = tmp_path.rglob("states.jsonl")
    records = [json.loads(line) for line in log.read_text().splitlines()]
    expected = ["state", "state"] if preview else ["state", "goto", "arc", "state", "gripper", "wait", "home"]
    if not preview:
        expected.append("state")
    assert [r["operation"] for r in records] == expected
    for record in records:
        right = record["arms"]["right"]
        assert right["joint_velocities_rad_s"] == ([0.]*6 if record["operation"] == "state" else [-.009]*6)
        assert len(right["joints"]) == 6 and right["joint_stamp"] > 0 and right["pose_stamp"] > 0
    assert report["success"] is result["success"] is None
    assert len(report["robot_calls"]) == (4 if preview else 16)
    assert source.count == (1 if preview else 3)
    assert report["step"] == result["step"] == (0 if preview else 28)
    assert report["step_limit"] == result["step_limit"] == 2000
    card = requests[0]["messages"][1]["content"][0]["text"]
    assert "2000" in card and "120 replies and 30 minutes" in card
    reply = next(m["content"] for m in requests[1]["messages"] if m["role"] == "tool")
    assert ("step 0 of 2000" if preview else "step 28 of 2000") in reply
    assert ("read-only" if preview else "live ROS control") in str(requests[0]["messages"])
    prompt = requests[0]["messages"][0]["content"]
    assert "snapshot" not in prompt.lower() and "frozen pictures" not in prompt.lower()
    assert "read-only" not in prompt.lower()
    assert ("dry_run=True" in card) == preview
    assert "robot.arc(arm, center, angle" in prompt
    assert "Seeing and measuring - no steps used" in prompt and "Reading - no steps used" in prompt
    assert "prefer keeping `pitch` between 60 and 150 degrees" in prompt
    assert "90 to 270 degrees" in prompt


@pytest.mark.parametrize("task", [False], indirect=True)
def test_budget_exhaustion_stops_the_cell_and_reports_total(task, tmp_path):
    from rua_harness.real.piper.evaluation import main

    replies, requests, _ = task
    replies.append(("python", dict(code="for _ in range(5): robot.wait(400)\nrobot.gripper('right', 'open')")))
    assert main() == 2
    report, = [json.loads(p.read_text()) for p in tmp_path.rglob("report.json")]
    assert report["end"] == "episode_over" and report["step"] == 2000
    assert len(requests) == 1
    assert [r["operation"] for r in map(json.loads, next(tmp_path.rglob("states.jsonl")).read_text().splitlines())] == ["wait"] * 5


def test_task_requires_live_cameras_sam_and_distinct_instruction(loopback, tmp_path, monkeypatch):
    from rua_harness.real.piper.evaluation import main

    common = ["piper", "--data", str(tmp_path), "--robot", "--with-cameras", "--sam3"]
    for args in [common + ["--task", " "], common + ["--task", "go", "--check"],
                 common + ["--task", "go", "--cell", "robot.home()"],
                 common[:-1] + ["--task", "go"], common[:-2] + ["--task", "go"],
                 ["piper", "--demo", "--sam3", "--task", "go"]]:
        monkeypatch.setattr(sys, "argv", args)
        with pytest.raises(SystemExit):
            main()
    assert not loopback[1]


def test_retired_plan_is_rejected_before_creating_a_session(loopback, monkeypatch, tmp_path):
    from rua_harness.real.piper.evaluation import main

    monkeypatch.setattr(sys, "argv", ["piper", "--demo", "--data", str(tmp_path),
                                     "--sam3", "--plan", "Inspect the red cube"])
    replies, requests = loopback
    replies.append(("finish", dict(status="stuck", summary="No observations.")))
    with pytest.raises(SystemExit) as error:
        main()
    assert error.value.code == 2
    assert not requests and not (tmp_path / "runs").exists()


def test_out_of_frame_depth_returns_the_shared_missing_spot(task, tmp_path):
    from rua_harness.real.piper.evaluation import main

    replies, requests, _ = task
    replies.extend([
        ("python", dict(code='print(robot.measure("red cube"))\nprint(robot.to_world("head",(740,310)))')),
        ("finish", dict(status="done", summary="Checked."))])
    assert main() == 0
    report, = [json.loads(p.read_text()) for p in tmp_path.rglob("report.json")]
    assert report["ok"] and report["robot_calls"]["to_world"] == 1 and not report["errors"]
    assert "no depth reading" in str(requests[1]["messages"][-1])


@pytest.mark.parametrize("status,summary", [
    ("stuck", "Ambiguous."), ("no_budget", "Out of time."), ("keep_partial", "One object."),
    ("done", "  "), ("unknown", "Checked."),
])
def test_incomplete_finish_after_measurement(task, tmp_path, status, summary):
    from rua_harness.real.piper.evaluation import main

    replies, requests, _ = task
    replies.extend([("python", dict(code='print(robot.measure("red cube"))')),
                    ("finish", dict(status=status, summary=summary))])
    assert main() == 2
    report, = [json.loads(p.read_text()) for p in tmp_path.rglob("report.json")]
    assert report["measurements"] and not report["ok"] and report["error"]
    assert len(requests) == 2 and report["finish"]["status"] == status


def test_done_without_overlay_does_not_execute_summary(task, tmp_path):
    from rua_harness.real.piper.evaluation import main

    replies, requests, _ = task
    replies.extend([("python", dict(code='print(robot.measure("red cube"))')),
                    ("finish", dict(status="done", summary="Do not call robot.home()."))])
    assert main() == 0
    report, = [json.loads(p.read_text()) for p in tmp_path.rglob("report.json")]
    assert report["robot_calls"] == {"measure": 1}
    assert len(requests) == 2


def test_read_only_task_refreshes_on_plain_look(task, tmp_path):
    from rua_harness.real.piper.evaluation import main

    replies, _, source = task
    replies.extend([
        ("python", dict(code='t=robot.measure("red cube")\nrobot.look(masks=t)')),
        ("python", dict(code='robot.look("all")')),
        ("finish", dict(status="done", summary="Checked the scene.")),
    ])
    assert main() == 0
    report, = [json.loads(p.read_text()) for p in tmp_path.rglob("report.json")]
    assert report["read_only"] and not report["measurements"][0]["current"]
    assert report["measurements"][0]["frame_id"] != report["frame_id"]
    assert source.count == 2


def test_unavailable_service_preserves_failure_report(task, monkeypatch, tmp_path):
    import httpx

    from rua_harness.real.piper.evaluation import main

    def offline(*args):
        raise httpx.ConnectError("tunnel offline")

    monkeypatch.setattr(httpx.HTTPTransport, "handle_request", offline)
    assert main() == 2
    path, = tmp_path.rglob("report.json")
    assert "tunnel offline" in json.loads(path.read_text())["error"]
    assert not task[1]


def test_console_observes_code_and_call_before_robot_returns(task, monkeypatch, tmp_path):
    from rua_harness.real.piper import planning
    from rua_harness.real.piper.evaluation import main
    from rua_harness.real.piper.monitor import current

    monkeypatch.setattr(planning, "health", lambda: None)
    replies, _, source = task
    original = source.call
    observed = []

    def observe(name, *args, **kwargs):
        state = current(tmp_path)
        if state and state["active"]:
            observed.append(state)
        return original(name, *args, **kwargs)

    source.call = observe
    replies.extend([("python", dict(code="print(robot.state())")), ("finish", dict(status="done", summary="Checked"))])
    assert main() == 0
    assert observed[0]["read_only"] is True
    assert [e["text"] for e in observed[0]["events"]][-2:] == ["print(robot.state())", "robot.state()"]
    final = current(tmp_path)
    assert not final["active"]
    assert "Checked" in final["events"][-1]["text"]
    assert any(e["kind"] == "result" and "left" in e["text"] for e in final["events"])


@pytest.mark.parametrize("skill_name", ["stack_cups", "stack_blocks"])
def test_task_skill_cli_injects_card_and_records_episode(task, tmp_path, skill_name):
    from pathlib import Path

    from rua_harness.real.piper.evaluation import main

    replies, requests, _ = task
    replies.extend([
        ("python", dict(code="robot.state()")),
        ("finish", dict(status="done", summary="Stacking task inspected.")),
    ])
    sys.argv.extend(["--task-skill", skill_name])

    assert main() == 0

    skill_path = Path(__file__).resolve().parents[2] / f"skills/piper/{skill_name}.md"
    skill_text = skill_path.read_text().strip()
    initial_card = requests[0]["messages"][1]["content"][0]["text"]
    assert "## Task-specific skill" in initial_card
    assert initial_card.count(skill_text) == 1
    assert "read-only robot session" in initial_card
    report, = [json.loads(path.read_text()) for path in tmp_path.rglob("report.json")]
    assert report["task_skill"] == skill_name
    episode = Path(report["episode"])
    assert (episode / "task_skill.md").read_text() == skill_text
    assert json.loads((episode / "task_skill.json").read_text())["name"] == skill_name
    events = [json.loads(line) for line in (episode / "events.jsonl").read_text().splitlines()]
    assert any(event.get("kind") == "piper_task_skill" and event.get("name") == skill_name
               for event in events)


def test_piper_model_settings_match_fr3_defaults_and_keep_120_replies(monkeypatch):
    from rua_harness.real.piper.planning import task_settings

    monkeypatch.delenv("RUA_HARNESS_MAX_TURNS", raising=False)
    settings = task_settings()
    assert settings.max_turns == 120
    assert settings.max_tokens == 4096
    assert settings.request_timeout_s == 900
    assert settings.reasoning_effort == "high"
    assert settings.stream is False
    assert settings.budget_s == 1800


def test_piper_model_settings_allow_explicit_turn_override(monkeypatch):
    from rua_harness.real.piper.planning import task_settings

    monkeypatch.setenv("RUA_HARNESS_MAX_TURNS", "90")
    assert task_settings().max_turns == 90
