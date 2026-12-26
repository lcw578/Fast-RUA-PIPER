"""Humble subprocess. One inherited socket, no listener, no driver startup."""

import argparse
import fcntl
import json
import os
import socket
import time
from contextlib import contextmanager, nullcontext
from pathlib import Path

from .calibration import ARCHIVE, DIGEST, load_models
from .capture import capture
from .model import CAMS, STEP_LIMIT
from .transport import read_meta, write_frame


@contextmanager
def motion_lock():
    """Allow only one writable PiPER session on this host."""
    path = os.environ.get("FAST_RUA_PIPER_LOCK", "/tmp/fast-rua-piper.motion.lock")
    fd = os.open(path, os.O_CREAT | os.O_RDWR, 0o600)
    try:
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError(f"PiPER motion session already active: {path}") from exc
        yield
    finally:
        try:
            fcntl.flock(fd, fcntl.LOCK_UN)
        finally:
            os.close(fd)


def _send_if_connected(connection, send, *args):
    # Never start another waypoint after the host has closed its private socket.
    if connection is not None:
        try:
            if not connection.recv(1, socket.MSG_PEEK | socket.MSG_DONTWAIT):
                raise RuntimeError("PiPER host disconnected")
        except BlockingIOError:
            pass
    send(*args)


@contextmanager
def source(config, *, robot=False, arms_only=False, allow_motion=False, timeout=6., connection=None):
    if config is None:
        from .demo import Demo

        demo = Demo()
        yield demo.snapshot, demo.cfg, None, None
        return

    from .__main__ import live

    models, cfg = load_models(config)
    # Observation and control share the review of the selected calibration.
    settings = {}
    if robot or config.match(ARCHIVE):
        try:
            settings = json.loads((config.parents[2] / "piper_motion.json").read_text())
        except (OSError, ValueError):
            if robot:
                raise
    review = settings.get("calibration_review", {})
    cfg["operator_verified"] = (
        cfg["calibration"]["calibration_sha256"] == DIGEST
        and review.get("calibration_sha256") == DIGEST
        and review.get("status") == "verified"
        and settings.get("workspace_frame") == "world"
    )
    writable = False
    if robot:
        from .commands import Commands
        if not cfg["operator_verified"]:
            raise ValueError("motion calibration does not match this observer")
        writable = allow_motion and os.getenv("ALLOW_MOTION") == "1" and settings.get("allow_motion") is True
    with (motion_lock() if writable else nullcontext()):
        with live(cfg, robot=robot, arms_only=arms_only, writable=writable) as (snapshot, _, node):
            commands = None
            if robot:
                class Feedback:
                    prepare = node.prepare

                    @staticmethod
                    def send(side, q, width):
                        _send_if_connected(connection, node.send, side, q, width)

                    @staticmethod
                    def read():
                        end = time.monotonic() + (timeout if commands is None else .12)
                        while True:
                            try:
                                return node.arm_feedback(models)
                            except ValueError as exc:
                                if time.monotonic() >= end:
                                    raise RuntimeError(f"missing dual-arm feedback: {exc}") from exc
                                time.sleep(.01)
                commands = Commands(Feedback(), models, settings, writable=writable, timeout=timeout)
            yield snapshot, cfg, models, commands


def acquire(snapshot, cfg, models, previous, timeout, *, poll_delay=.005, after=0.):
    end = time.monotonic() + timeout
    while True:
        snap = snapshot()
        try:
            if snap.ready and any(
                v.stamp <= previous.get(c, 0) or min(v.stamp, v.depth_stamp) <= after
                for c, v in snap.views.items()
            ):
                raise ValueError("waiting for new images on all three cameras")
            result = capture(snap, cfg, models)
            previous.update({c: snap.views[c].stamp for c in CAMS})
            return result
        except ValueError as exc:
            if time.monotonic() >= end:
                raise TimeoutError(f"no synchronized observation: {exc}") from exc
        if poll_delay:
            time.sleep(poll_delay)


def dispatch(commands, request):
    from .commands import Refused

    name = request["name"]
    if name not in ("state", "goto", "arc", "home", "gripper", "wait"):
        raise ValueError("unknown robot call")
    try:
        result = getattr(commands, name)(*request["args"], **request["kwargs"])
        if name != "state":
            result["steps_left"] = max(0, STEP_LIMIT - commands.step)
        return dict(result=result)
    except (ValueError, TypeError, RuntimeError, OSError) as exc:
        if commands.failed:
            return dict(kind="RobotError", error=str(exc), step=commands.step,
                        locked=True, feedback=commands.last_feedback)
        if isinstance(exc, Refused):
            return dict(kind="NotExecuted", error=str(exc))
        if isinstance(exc, (ValueError, TypeError)):
            return dict(kind="ValueError", error=str(exc))
        return dict(kind="RobotError", error=str(exc), step=commands.step)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("fd", type=int)
    parser.add_argument("timeout", type=float)
    parser.add_argument("--config", type=Path)
    parser.add_argument("--waypoints", type=Path)
    parser.add_argument("--robot", action="store_true")
    parser.add_argument("--arms-only", action="store_true")
    parser.add_argument("--allow-motion", action="store_true")
    args = parser.parse_args()
    with socket.socket(fileno=args.fd) as sock, sock.makefile("wb") as stream:
        with sock.makefile("rb") as requests:
            first = requests.read(1)
            if not first:
                return
            try:
                with source(args.config, robot=args.robot, arms_only=args.arms_only,
                            allow_motion=args.allow_motion, timeout=args.timeout, connection=sock) as (
                                snapshot, cfg, models, commands
                            ):
                    if commands is not None:
                        commands.waypoints = args.waypoints
                    previous = {}
                    after = 0.
                    op = first
                    while op:
                        if op == b"!" and commands is not None:
                            request = read_meta(requests)
                            response = dispatch(commands, request)
                            if (request["name"] in ("goto", "arc", "gripper", "home")
                                    and not request["kwargs"].get("dry_run")
                                    and response.get("kind") in (None, "RobotError")):
                                # The latest buffered RGB or depth can predate command completion.
                                after = time.time()
                            write_frame(stream, response)
                        elif op == b"?" and not args.arms_only:
                            try:
                                frame = acquire(snapshot, cfg, models, previous, args.timeout, after=after)
                            except TimeoutError as exc:
                                write_frame(stream, {"error": str(exc)})
                            else:
                                write_frame(stream, *frame)
                        else:
                            raise ValueError("invalid session request")
                        op = requests.read(1)
            except (ValueError, KeyError, TypeError, OSError, ImportError, RuntimeError) as exc:
                write_frame(stream, {"error": f"{type(exc).__name__}: {exc}"})


if __name__ == "__main__":
    main()
