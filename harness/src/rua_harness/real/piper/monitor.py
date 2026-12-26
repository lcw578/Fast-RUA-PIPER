"""Local, per-episode console feed. Only the episode knows how to stop itself."""

import hashlib
import json
import os
import re
import socket
import threading
import time

MAX_EVENTS = 200


def _address(run):
    # Linux abstract sockets disappear with the task, even after a crash.
    return "\0piper-" + hashlib.sha256(os.fsencode(run.resolve())).hexdigest()


def _write(path, data):
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(data, ensure_ascii=False), encoding="utf-8")
    tmp.replace(path)


def current(data):
    candidates = []
    for mode in ("live", "preview"):
        try:
            name = (data / f"console-{mode}").read_text()
            if not re.fullmatch(r"robot-[\w-]+", name):
                continue
            run = data / "runs" / name
            state = json.loads((run / "console.json").read_text())
            if state["active"]:
                with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as client:
                    try:
                        client.connect(_address(run))
                    except OSError:
                        state.update(active=False, status="lost")
            candidates.append(state)
        except (OSError, ValueError, KeyError):
            continue
    return max(candidates, default=None, key=lambda s: (
        s["active"], s["active"] and not s["read_only"], s["started"]))


def interrupt(data, task_id):
    task = current(data)
    if not task or not task["active"] or task["id"] != task_id:
        return False
    with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as client:
        try:
            client.settimeout(.2)
            client.sendto(b"stop", _address(data / "runs" / task_id))
            return True
        except OSError:
            return False


class Monitor:
    def __init__(self, run, instruction, model, cancel, stop_arms):
        self.run = run
        self.cancel = cancel
        self.stop_arms = stop_arms
        self.lock = threading.RLock()
        self.thread = None
        self.requested = False
        self.state = dict(id=run.name, instruction=instruction, model=model, started=time.time(),
                          active=False, read_only=True, events=[], arms={}, status="running")

    def __enter__(self):
        self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        self.sock.bind(_address(self.run))
        return self

    def activate(self, preview):
        if type(preview) is not bool:
            raise ValueError("missing PiPER access mode")
        self.state.update(active=True, read_only=preview)
        self._save()
        mode = "preview" if preview else "live"
        pointer = self.run / "pointer"
        pointer.write_text(self.run.name)
        pointer.replace(self.run.parents[1] / f"console-{mode}")
        self.thread = threading.Thread(target=self._listen, daemon=True)
        self.thread.start()

    def _save(self):
        _write(self.run / "console.json", self.state)

    def emit(self, kind, text, **fields):
        with self.lock:
            events = self.state["events"]
            events.append(dict(kind=kind, text=text[:16000], time=time.time(), **fields))
            del events[:-MAX_EVENTS]
            self._save()

    def _listen(self):
        while True:
            msg = self.sock.recv(16)
            if msg == b"close":
                return
            if msg == b"stop":
                break
        self.requested = True
        self.cancel()
        with self.lock:
            self.state["status"] = "stopping"
        if not self.state["read_only"]:
            try:
                arms = self.stop_arms()
            except Exception as exc:
                arms = {s: dict(ok=False, message=str(exc)) for s in ("left", "right")}
            with self.lock:
                self.state["arms"] = arms
            for side, result in arms.items():
                self.state["events"].append(dict(
                    kind="stop", text=f"{side}: 驱动回执 {'已收到' if result['ok'] else '失败'} · "
                    f"{result['message']}", side=side, ok=result["ok"], time=time.time()))
                del self.state["events"][:-MAX_EVENTS]
        with self.lock:
            self._save()

    def __exit__(self, kind, exc, tb):
        with self.sock:
            if not self.thread:
                return
            self.sock.sendto(b"close", _address(self.run))
            self.thread.join()
        status = "interrupted" if self.requested or isinstance(exc, KeyboardInterrupt) else (
            "error" if exc else self.state["status"])
        self.state.update(active=False, status="ended" if status == "running" else status)
        self._save()
