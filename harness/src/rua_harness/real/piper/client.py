"""Use one private system Python child for a PiPER session."""

import os
import socket
import subprocess
from io import BytesIO
from pathlib import Path

from .model import MAX_WAIT, STEP_LIMIT, STEP_S
from .transport import read_frame, read_meta, write_frame


class ObserverClient:
    def __init__(self, *, config=None, demo=False, timeout=6.0, robot=False, arms_only=False, allow_motion=False):
        if demo == (config is not None) or not 0 < timeout <= 120:
            raise ValueError("choose a demo or an observer config and a timeout in (0, 120]")
        if (robot and demo) or (arms_only and not robot):
            raise ValueError("robot sessions require live feedback")
        self.robot, self.arms_only, self.allow_motion = robot, arms_only, allow_motion
        self.config = config
        self.waypoints = None
        self.timeout = timeout
        self.proc = None

    def __enter__(self):
        env = os.environ.copy()
        for key in ("PYTHONHOME", "PYTHONPATH", "VIRTUAL_ENV"):
            env.pop(key, None)
        env.update(
            PYTHONNOUSERSITE="1",
            PYTHONDONTWRITEBYTECODE="1",
            ROS_LOCALHOST_ONLY=env.get("PIPER_LOCALHOST_ONLY", "0") if self.robot else "1",
            PIPER_SRC=str(Path(__file__).resolve().parents[3]),
        )
        script = "set -e\n"
        if self.config is not None:
            script += 'source "${ROS_SETUP:-/opt/ros/humble/setup.bash}"\n'
        if self.robot:
            script += 'source "${PIPER_ROS_SETUP:-$HOME/piper_ros/install/setup.bash}"\n'
            script += (
                'if [[ -n "${PIPER_FCL_PATH:-}" ]]; then '
                'export PYTHONPATH="${PIPER_FCL_PATH}${PYTHONPATH:+:$PYTHONPATH}"; fi\n'
            )
        script += (
            'export PYTHONPATH="$PIPER_SRC${PYTHONPATH:+:$PYTHONPATH}"\n'
            'exec /usr/bin/python3 -m rua_harness.real.piper.server "$@"'
        )
        self.sock, child = socket.socketpair()
        with child:
            cmd = ["bash", "-c", script, "piper-observer", str(child.fileno()), str(self.timeout)]
            if self.robot:
                cmd.append("--robot")
                if self.waypoints is not None:
                    cmd.extend(["--waypoints", str(self.waypoints)])
                if self.arms_only:
                    cmd.append("--arms-only")
                if self.allow_motion:
                    cmd.append("--allow-motion")
            if self.config is not None:
                cmd.extend(["--config", str(self.config)])
            try:
                self.proc = subprocess.Popen(
                    cmd, pass_fds=(child.fileno(),), env=env, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL
                )
            except OSError:
                self.sock.close()
                raise
        self.sock.settimeout((4*self.timeout if self.robot else self.timeout) + 10)
        self.stream = self.sock.makefile("rb")
        return self

    def fetch(self):
        self.sock.sendall(b"?")
        meta, arrays = read_frame(self.stream)
        return meta, arrays

    def call(self, name, args=(), kwargs=None):
        from ...kernel.host import CallFailed

        if not self.robot:
            raise CallFailed("NotExecuted", "PiPER observation is read-only")
        payload = BytesIO(b"")
        write_frame(payload, dict(name=name, args=args, kwargs=kwargs or {}))
        # A single request can wait for many individually confirmed waypoints.
        extra_steps = {"goto": STEP_LIMIT, "arc": STEP_LIMIT, "wait": MAX_WAIT}.get(name, 0)
        timeout = self.sock.gettimeout()
        try:
            if extra_steps:
                self.sock.settimeout(timeout + extra_steps * STEP_S)
            self.sock.sendall(b"!" + payload.getvalue())
            response = read_meta(self.stream)
        except (OSError, ValueError) as exc:
            self.close()
            failure = CallFailed("RobotError", "lost connection to PiPER feedback")
            failure.locked = True
            raise failure from exc
        finally:
            if extra_steps and self.sock.fileno() >= 0:
                self.sock.settimeout(timeout)
        if "error" in response:
            failure = CallFailed(response.get("kind", "RobotError"), response["error"])
            failure.step = response.get("step")
            failure.locked = response.get("locked", False)
            failure.feedback = response.get("feedback")
            raise failure
        return response["result"]

    def close(self):
        if self.proc is None:
            return
        self.stream.close()
        self.sock.close()
        try:
            self.proc.wait(timeout=3)
        except subprocess.TimeoutExpired:
            self.proc.kill()
            self.proc.wait()
        self.proc = None

    def __exit__(self, *exc):
        self.close()


class Replay:
    """Always return the same recorded acquisition. Never import ROS."""

    def __init__(self, path):
        with Path(path).open("rb") as stream:
            self.frame = read_frame(stream)
            if stream.read(1):
                raise ValueError("unexpected data after observation")
        self.frame[0]["replay"] = True
        self.frame[0]["operator_verified"] = False

    def fetch(self):
        return self.frame
