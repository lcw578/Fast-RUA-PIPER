import sys
from types import SimpleNamespace

import pytest

from rua_harness.real.piper import emergency_stop


def test_both_stop_attempts_right_when_left_service_is_unavailable(monkeypatch):
    calls = []

    class Client:
        def __init__(self, service):
            self.service = service

        def wait_for_service(self, timeout_sec):
            calls.append(self.service)
            return self.service == emergency_stop.SERVICES["right"]

        def call_async(self, request):
            return SimpleNamespace(done=lambda: True, exception=lambda: None,
                                   result=lambda: SimpleNamespace(success=True, message="stopped"))

    node = SimpleNamespace(create_client=lambda kind, service: Client(service), destroy_node=lambda: None)
    monkeypatch.setattr(emergency_stop.rclpy, "init", lambda args: None)
    monkeypatch.setattr(emergency_stop.rclpy, "shutdown", lambda: None)
    monkeypatch.setattr(emergency_stop.rclpy, "spin_until_future_complete", lambda *args, **kwargs: None)
    monkeypatch.setattr(emergency_stop, "Node", lambda name: node)

    with pytest.raises(RuntimeError, match="unavailable for left"):
        emergency_stop.stop(("left", "right"))

    assert calls == [emergency_stop.SERVICES["left"], emergency_stop.SERVICES["right"]]


def test_keyboard_interrupt_stops_before_episode_evidence(monkeypatch, tmp_path):
    monkeypatch.setitem(sys.modules, "httpx", SimpleNamespace(HTTPError=Exception))
    from rua_harness.real.piper import evaluation
    from rua_harness.real.piper.planning import TaskSession

    events = []
    source = SimpleNamespace(robot=True)
    session = TaskSession(source, "test", tmp_path, {})
    session.host = SimpleNamespace(robot=True, feedback={"read_only": False}, step=1, step_limit=2000)
    monkeypatch.setenv("ALLOW_MOTION", "1")
    monkeypatch.setattr(evaluation, "operator_stop", lambda: events.append("stop") or
                        SimpleNamespace(stdout="left: stopped\nright: stopped\n"))
    monkeypatch.setattr(evaluation, "evidence", lambda *args: events.append("evidence") or {})

    try:
        raise KeyboardInterrupt
    except KeyboardInterrupt:
        session.conclude(60)

    assert events == ["stop", "evidence"]


def test_console_submits_both_stops_before_waiting_for_either_response():
    from concurrent.futures import Future

    sent = []
    replies = [Future(), Future()]

    class Client:
        def __init__(self, service):
            self.service = service

        def service_is_ready(self):
            return True

        def call_async(self, request):
            sent.append(self.service)
            return replies[len(sent)-1]

    def spin(node, timeout_sec):
        assert len(sent) == 2
        replies[0].set_exception(RuntimeError("no response"))
        replies[1].set_result(SimpleNamespace(success=True, message="sent"))

    node = SimpleNamespace(create_client=lambda kind, service: Client(service))
    results = emergency_stop.request_both(node, spin)
    assert sent == ["/piper_left_ctrl_node/emergency_stop", "/piper_right_ctrl_node/emergency_stop"]
    assert not results["left"]["ok"] and results["right"] == {"ok": True, "message": "sent"}
