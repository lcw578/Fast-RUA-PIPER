import subprocess

import pytest

from rua_harness.real.piper import evaluation
from rua_harness.real.piper.server import motion_lock


def test_motion_lock_rejects_a_second_writable_session(tmp_path, monkeypatch):
    monkeypatch.setenv("FAST_RUA_PIPER_LOCK", str(tmp_path / "motion.lock"))
    with motion_lock():
        with pytest.raises(RuntimeError, match="already active"):
            with motion_lock():
                pass


def test_operator_stop_calls_both_verified_services(monkeypatch):
    calls = []

    def fake_run(command, **kwargs):
        calls.append((command, kwargs))
        return subprocess.CompletedProcess(command, 0, stdout="left: stopped\nright: stopped\n", stderr="")

    monkeypatch.setattr(evaluation.subprocess, "run", fake_run)
    result = evaluation.operator_stop()

    assert result.returncode == 0
    assert "emergency_stop both" in calls[0][0][-1]
    assert calls[0][1]["start_new_session"] is True
    assert calls[0][1]["timeout"] == 8
