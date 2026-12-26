import json
import os
import subprocess
from pathlib import Path

SCRIPT = Path(__file__).resolve().parents[2] / "scripts/piper_observer.sh"
EVAL = Path(__file__).resolve().parents[3] / "examples" / "eval" / "eval_piper.sh"
ROOT = Path(__file__).resolve().parents[2]


def run(*args):
    return subprocess.run([str(SCRIPT), *args], capture_output=True, text=True, timeout=10)


def test_check_modes(tmp_path, monkeypatch):
    # This test expects no publishers, even on the workstation with live cameras.
    monkeypatch.setenv("ROS_DOMAIN_ID", "97")
    demo = run("--demo", "--check")
    assert demo.returncode == 0, demo.stderr
    assert json.loads(demo.stdout)["mode"] == "demo"
    missing = run("--check", "--timeout", "0.15")
    assert missing.returncode == 2, missing.stderr
    report = json.loads(missing.stdout)
    assert not report["ready"] and report["mode"] == "ros"
    assert len(report["streams"]) == 13
    assert all(not stream["received"] for stream in report["streams"].values())
    assert run("--check", "--config", str(tmp_path / "absent")).returncode != 0


def test_harness_cli_exposes_explicit_motion_opt_in():
    env = os.environ.copy()
    env["PYTHONPATH"] = str(ROOT / "src")
    result = subprocess.run(
        ["python3", "-m", "rua_harness.real.piper", "--harness", "--help"],
        cwd=ROOT.parent.parent,
        env=env,
        capture_output=True,
        text=True,
        timeout=10,
    )
    assert result.returncode == 0, result.stderr
    assert "--allow-motion" in result.stdout


def test_eval_defaults_to_check_without_motion_opt_in(tmp_path):
    capture = tmp_path / "args.txt"
    fake_python = tmp_path / "python"
    fake_python.write_text("#!/usr/bin/env bash\nprintf '%s\n' \"$@\" > \"$CAPTURE\"\n")
    fake_python.chmod(0o755)
    env = os.environ.copy()
    env.pop("ALLOW_MOTION", None)
    env["RUA_HARNESS_PYTHON"] = str(fake_python)
    env["CAPTURE"] = str(capture)
    result = subprocess.run([str(EVAL), "--demo"], env=env, capture_output=True, text=True, timeout=10)
    assert result.returncode == 0, result.stderr
    args = capture.read_text().splitlines()
    assert "--check" in args
    assert "--demo" in args
    assert "--allow-motion" not in args


def test_eval_motion_opt_in_preserves_only_explicit_robot_mode(tmp_path):
    capture = tmp_path / "args.txt"
    fake_python = tmp_path / "python"
    fake_python.write_text("#!/usr/bin/env bash\nprintf '%s\n' \"$@\" > \"$CAPTURE\"\n")
    fake_python.chmod(0o755)
    env = os.environ.copy()
    env["ALLOW_MOTION"] = "1"
    env["RUA_HARNESS_PYTHON"] = str(fake_python)
    env["CAPTURE"] = str(capture)
    result = subprocess.run([str(EVAL), "--demo"], env=env, capture_output=True, text=True, timeout=10)
    assert result.returncode == 0, result.stderr
    assert "--allow-motion" not in capture.read_text().splitlines()

    result = subprocess.run(
        [str(EVAL), "--robot", "--with-cameras", "--task", "move the cube"],
        env=env,
        capture_output=True,
        text=True,
        timeout=10,
    )
    assert result.returncode == 0, result.stderr
    args = capture.read_text().splitlines()
    assert "--allow-motion" in args
    assert "--task" in args
    assert "move the cube" in args


def test_eval_keeps_explicit_robot_read_only_mode_without_check(tmp_path):
    capture = tmp_path / "args.txt"
    fake_python = tmp_path / "python"
    fake_python.write_text("#!/usr/bin/env bash\nprintf '%s\n' \"$@\" > \"$CAPTURE\"\n")
    fake_python.chmod(0o755)
    env = os.environ.copy()
    env.pop("ALLOW_MOTION", None)
    env["RUA_HARNESS_PYTHON"] = str(fake_python)
    env["CAPTURE"] = str(capture)
    result = subprocess.run([str(EVAL), "--robot"], env=env, capture_output=True, text=True, timeout=10)
    assert result.returncode == 0, result.stderr
    args = capture.read_text().splitlines()
    assert "--robot" in args
    assert "--check" not in args
    assert "--allow-motion" not in args
