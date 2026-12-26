"""Console boundaries. No test here talks to the ROS drivers."""
import json
from threading import Thread
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import pytest


@pytest.mark.parametrize("preview", [True, False])
def test_stop_is_bound_to_active_task_and_actual_mode(tmp_path, preview):
    from rua_harness.real.piper.monitor import Monitor, current, interrupt

    actions = []
    run = tmp_path / "runs/robot-abc"
    run.mkdir(parents=True)

    def stop_arms():
        actions.append("both")
        return {"left": {"ok": False, "message": "timeout"}, "right": {"ok": True, "message": "sent"}}

    with Monitor(run, "inspect", "model", lambda: actions.append("interrupt"), stop_arms) as task:
        task.activate(preview)
        task.emit("code", "robot.state()", turn=1)
        state = current(tmp_path)
        assert state["active"] and state["read_only"] is preview
        assert state["events"][-1]["text"] == "robot.state()"
        assert not interrupt(tmp_path, "robot-other")
        assert not actions
        assert interrupt(tmp_path, state["id"])
        assert interrupt(tmp_path, state["id"])
    state = current(tmp_path)
    assert not state["active"] and not interrupt(tmp_path, state["id"])
    assert actions.count("interrupt") == 1
    if preview:
        assert actions == ["interrupt"] and state["arms"] == {}
    else:
        assert actions.count("both") == 1
        assert state["arms"]["left"]["ok"] is False and state["arms"]["right"]["ok"] is True


def test_live_task_has_priority_over_concurrent_preview(tmp_path):
    from rua_harness.real.piper.monitor import Monitor, current

    for name in ("robot-live", "robot-preview"):
        (tmp_path / "runs" / name).mkdir(parents=True)
    with Monitor(tmp_path / "runs/robot-live", "a", "m", None, None) as live:
        live.activate(False)
        with Monitor(tmp_path / "runs/robot-preview", "b", "m", None, None) as preview:
            preview.activate(True)
            assert current(tmp_path)["id"] == "robot-live"


def test_monitor_keeps_latest_200_records(tmp_path):
    from rua_harness.real.piper.monitor import MAX_EVENTS, Monitor

    run = tmp_path / "runs/robot-records"
    run.mkdir(parents=True)
    with Monitor(run, "inspect", "model", lambda: None, lambda: {}) as task:
        task.activate(True)
        for index in range(MAX_EVENTS + 5):
            task.emit("assistant", f"reply {index}", reasoning=f"thought {index}")
        assert len(task.state["events"]) == 200
        assert task.state["events"][0]["text"] == "reply 5"
        assert task.state["events"][-1]["reasoning"] == "thought 204"


def test_stop_only_from_console_origin_for_current_run(tmp_path):
    from rua_harness.real.piper.console import serve
    from rua_harness.real.piper.monitor import Monitor

    run = tmp_path / "runs/robot-test"
    run.mkdir(parents=True)
    actions = []
    with Monitor(run, "inspect", "model", lambda: actions.append("interrupted"), None) as task:
        task.activate(True)
        with serve(tmp_path, 0, lambda: {}) as server:
            thread = Thread(target=server.serve_forever, daemon=True)
            thread.start()
            base = "http://127.0.0.1:" + str(server.server_port)
            try:
                state = json.load(urlopen(base + "/api/state"))
                assert state["task"]["id"] == "robot-test"
                url = base + "/api/stop"
                headers = {"Origin": base, "X-PiPER-Task": "robot-test"}
                for change, status in [({"Origin": "https://other.invalid"}, 403),
                                       ({"Host": "invalid"}, 403), ({"X-PiPER-Task": "robot-old"}, 409)]:
                    with pytest.raises(HTTPError) as exc:
                        urlopen(Request(url, b"", headers | change))
                    assert exc.value.code == status
                assert not actions
                assert urlopen(Request(url, b"", headers)).status == 202
            finally:
                server.shutdown()
    assert actions == ["interrupted"]


def test_old_camera_frame_is_not_served_as_live(tmp_path):
    import time

    from rua_harness.real.piper.console import serve

    frames = {"head": (time.time(), b"new"), "left_wrist": (time.time()-12, b"old")}
    with serve(tmp_path, 0, lambda: frames) as server:
        thread = Thread(target=server.serve_forever, daemon=True)
        thread.start()
        base = "http://127.0.0.1:" + str(server.server_port)
        try:
            assert urlopen(base + "/camera/head").read() == b"new"
            for name in ("left_wrist", "right_wrist"):
                with pytest.raises(HTTPError) as exc:
                    urlopen(base + "/camera/" + name)
                assert exc.value.code == 503
        finally:
            server.shutdown()
