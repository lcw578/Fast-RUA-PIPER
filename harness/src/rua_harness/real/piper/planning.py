"""Fast-RUA model tasks for PiPER preview and live control."""

import json
import os
import signal
import socket
import time
from copy import deepcopy

import httpx

from ...kernel.host import brief
from ...runtime.episode import Episode, Settings
from .cloud_probe import BASE, MODEL, SAM, health
from .monitor import Monitor
from .session import PiPERSession


class TunnelSettings(Settings):
    def api_key(self):
        # The local model tunnel never needs the operator's API credentials.
        return "unused"


def task_settings():
    max_turns = int(os.environ.get("RUA_HARNESS_MAX_TURNS", "120"))
    if max_turns < 1:
        raise ValueError("RUA_HARNESS_MAX_TURNS must be at least 1")
    return TunnelSettings(
        api_base=BASE + "/v1", model=MODEL, stream=False, reasoning_effort="high", sam3_url=SAM,
        depth=True, ladder=False, max_tokens=4096, max_turns=max_turns,
        budget_s=1800, request_timeout_s=Settings.request_timeout_s,
    )


class TaskSession(PiPERSession):
    deadline_budgets = 1
    finish_summary = "Report observed results and unresolved items. Identify previews as predictions."

    def __init__(self, source, instruction, run, report, task_skill=None):
        super().__init__(source, instruction, sam3=True, task_skill=task_skill)
        self.run = run
        self.summary = report
        report.update(measurements=[], success=None)

    monitor = None

    def dispatch(self, name, args, kwargs):
        if self.monitor is None:
            return super().dispatch(name, args, kwargs)
        started = time.monotonic()
        self.monitor.emit("call", f"robot.{name}({brief(args, kwargs)})", step=self.step)
        if self.monitor.requested:
            raise KeyboardInterrupt
        try:
            result = super().dispatch(name, args, kwargs)
        except Exception as exc:
            self.monitor.emit("error", f"robot.{name} · {exc}", step=self.step)
            raise
        elapsed = time.monotonic() - started
        self.monitor.emit("return", f"robot.{name} · {elapsed:.3f} s", step=self.step,
                          ok=bool(getattr(result, "ok", True)))
        return result

    def card(self, settings):
        text, flags = super().card(settings)
        self.summary.update(flags)
        if self.monitor:
            self.monitor.activate(flags["read_only"])
        return text, flags

    def tools(self):
        tools = deepcopy(super().tools())
        finish = next(t["function"] for t in tools if t["function"]["name"] == "finish")
        fields = finish["parameters"]["properties"]
        fields["status"]["enum"].append("done")
        fields["status"]["description"] = (
            "Use done for a completed request, stuck for missing evidence or an unavailable action, "
            "no_budget when steps, time or replies run out, or keep_partial to preserve progress."
        )
        fields["summary"]["description"] = self.finish_summary
        finish["description"] = "End this session and report the result. There is no automatic success judge."
        return tools

    def nudge_text(self):
        return "Use python to continue the task or finish to report the outcome."

    def finished_text(self):
        return "Task episode ended."

    def conclude(self, timeout_s):
        from .evaluation import evidence, operator_stop_if_interrupted

        if self.host is not None:
            if self.monitor and self.monitor.requested:
                return self.verdict
            operator_stop_if_interrupted(self.host, self.summary)
            self.summary.update(self.verdict)
            self.summary.update(evidence(self.host, self.run, []))
        return self.verdict

    def report(self, finish):
        return dict(agent_report=finish, success=None, read_only=self.summary["read_only"],
                    calibration_verified=self.summary.get("calibration_verified", False),
                    measurements=self.summary["measurements"])


class MonitoredEpisode(Episode):
    """Publish the model's code before entering the sandbox, not after it returns."""

    def _cell(self, code):
        self.session.monitor.emit("code", code, turn=self.turns)
        result = super()._cell(code)
        self.session.monitor.emit("result", result, turn=self.turns)
        return result

    def _setup(self):
        original = self.rec.event

        def publish(row):
            original(row)
            kind = row.get("kind")
            if kind == "reply":
                calls = ", ".join(row.get("calls", [])) or "无工具调用"
                message = row.get("text") or f"模型返回 · {calls}"
                self.session.monitor.emit("assistant", message, reasoning=row.get("reasoning") or "",
                                          calls=row.get("calls", []), turn=row.get("turn"))
            elif kind == "request" and not row.get("error"):
                self.session.monitor.emit("thinking", "模型正在生成响应", turn=row.get("turn"))
            elif kind == "error":
                self.session.monitor.emit("error", str(row.get("error", "模型请求失败"))[:1000])

        self.rec.event = publish
        super()._setup()

    def _wrap_up(self):
        monitor = self.session.monitor
        if monitor.requested:
            self.end = "operator_stop"
        elif self.session.motion_fault:
            self.end = "motion_fault"
            self.finish = None
            self.session.summary["error"] = self.session.motion_fault
        super()._wrap_up()
        if self.finish:
            monitor.emit("finish", f"{self.finish['status']} · {self.finish['summary']}", turn=self.turns)
        elif not monitor.requested:
            monitor.emit("error", self.session.motion_fault or " · ".join([self.end, *self.errors]))


def run_episode(args, source, run, report):
    session = TaskSession(source, args.task.strip(), run, report, task_skill=getattr(args, "task_skill", None))
    report["task"] = session.instruction
    try:
        health()
    except httpx.HTTPError as exc:
        raise RuntimeError(f"PiPER tunnel health check failed: {exc}") from exc
    settings = task_settings()
    settings.images_max, settings.images_low = 9, 3
    settings.cell_cpu_s, settings.cell_idle_s, settings.cell_total_s = 10, 30, 60
    settings.nudges = 1
    episode = MonitoredEpisode(session, settings, run)
    report["episode"] = str(episode.rec.dir)
    def cancel():
        report["console_interrupt"] = True
        # Disconnect the private waypoint stream before interrupting Python.
        if hasattr(source, "sock"):
            try:
                source.sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
        os.kill(os.getpid(), signal.SIGINT)

    def stop_arms():
        from .evaluation import operator_stop

        report["operator_stop_attempted"] = True
        return json.loads(operator_stop(receipts=True).stdout)

    monitor = session.monitor = Monitor(run, session.instruction, MODEL, cancel, stop_arms)
    monitor.state["episode"] = str(episode.rec.dir)
    try:
        with monitor:
            episode.run()
    finally:
        if monitor.requested:
            report["console_arms"] = monitor.state["arms"]
            report.update(end="operator_stop", finish=episode.finish, model=MODEL,
                          robot_calls=episode.robot_calls, turns=episode.turns,
                          errors=session.errors + episode.errors, failed_cells=[])
    if monitor.requested:
        raise KeyboardInterrupt
    finish = episode.finish or {}
    report.update(end=episode.end, finish=finish, model=MODEL, robot_calls=episode.robot_calls,
                  turns=episode.turns, errors=session.errors + episode.errors)
    cells = episode.rec.dir / "cells.jsonl"
    report["failed_cells"] = []
    if cells.exists():
        for line in cells.read_text().splitlines():
            cell = json.loads(line)
            if cell["error"] or cell["stopped"] or cell["restarted"]:
                report["failed_cells"].append(cell["cell"])
    report["ok"] = (
        episode.end == "finish" and finish.get("status") == "done"
        and bool(finish.get("summary", "").strip())
        and bool(report["robot_calls"])
        and not report["failed_cells"] and not report["errors"]
    )
    if not report["ok"]:
        report.setdefault("error", "Episode incomplete. Check finish, robot_calls, measurements, errors and failed_cells.")
