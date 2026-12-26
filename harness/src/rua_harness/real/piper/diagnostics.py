"""Structured post-episode diagnostics for PiPER task reports.

The model transcript and the low-level driver errors answer different questions.
This module keeps those questions separate so a report can distinguish an
execution fault from a task constraint that was never verified.
"""

from __future__ import annotations

import json
import re
from collections import Counter, defaultdict
from pathlib import Path
from typing import Any


_COLORS = ("red", "green", "blue")
_COLOR_RE = re.compile(r"\b(red|green|blue)\b", re.I)


def _read_jsonl(path: Path) -> list[dict[str, Any]]:
    rows: list[dict[str, Any]] = []
    try:
        for line in path.read_text(encoding="utf-8").splitlines():
            try:
                value = json.loads(line)
            except (TypeError, ValueError):
                continue
            if isinstance(value, dict):
                rows.append(value)
    except OSError:
        pass
    return rows


def _episode_dir(report: dict[str, Any], run: Path) -> Path | None:
    value = report.get("episode")
    if not value:
        return None
    path = Path(value)
    return path if path.is_absolute() else run / path


def _failed_cells(report: dict[str, Any], run: Path) -> list[dict[str, Any]]:
    episode = _episode_dir(report, run)
    if episode is None:
        return []
    rows = _read_jsonl(episode / "cells.jsonl")
    failed = []
    for row in rows:
        if not (row.get("error") or row.get("stopped") or row.get("restarted")):
            continue
        calls = row.get("calls") or []
        last_call = calls[-1] if calls and isinstance(calls[-1], dict) else None
        failed.append({
            "cell": row.get("cell"),
            "turn": row.get("turn"),
            "step_before": row.get("step_before"),
            "step_after": row.get("step_after"),
            "error": row.get("error"),
            "stopped": bool(row.get("stopped")),
            "restarted": bool(row.get("restarted")),
            "last_call": last_call,
        })
    return failed


def _classify(text: str) -> str:
    value = str(text or "").lower()
    if (
        "unexpected left movement" in value
        or "unexpected right movement" in value
        or "unexpected arm movement" in value
    ):
        return "unexpected_arm_motion"
    if "arrival unconfirmed" in value or "no confirmed" in value:
        return "arrival_unconfirmed"
    if "missing dual-arm feedback" in value or "feedback" in value and "wait" in value:
        return "feedback_unavailable"
    if "ik_no_solution" in value or "no bounded ik solution" in value:
        return "ik_no_solution"
    if "self_collision" in value or "self collision" in value:
        return "self_collision"
    if "inter_arm" in value or "inter-arm" in value or "sweep" in value:
        return "inter_arm_sweep"
    if "joint limit" in value or "joint_limits" in value:
        return "joint_limit"
    if "workspace" in value:
        return "workspace"
    if "table" in value and ("height" in value or "below" in value):
        return "table_height"
    if "gripper" in value or "holding" in value:
        return "gripper_state"
    if "not found" in value or "missing" in value:
        return "object_or_observation_missing"
    if "episodeover" in value or "episode over" in value:
        return "episode_over"
    return "runtime_error"


def _preflight_summary(run: Path) -> dict[str, Any]:
    rows = _read_jsonl(run / "goto_preflight.jsonl")
    solver_attempts: Counter[str] = Counter()
    record_reasons: Counter[str] = Counter()
    stages: Counter[str] = Counter()
    arms: dict[str, Counter[str]] = defaultdict(Counter)
    refused = accepted = 0
    examples: list[dict[str, Any]] = []
    for row in rows:
        outcome = row.get("preflight")
        if outcome == "refused":
            refused += 1
        elif outcome:
            accepted += 1
        for reason, count in (row.get("counts") or {}).items():
            if isinstance(count, (int, float)):
                name = str(reason)
                solver_attempts[name] += int(count)
                record_reasons[name] += 1
                arms[str(row.get("arm"))][str(reason)] += int(count)
        for failure in row.get("failures") or []:
            if not isinstance(failure, dict):
                continue
            stage = failure.get("stage")
            reason = failure.get("reason")
            if stage:
                stages[str(stage)] += 1
            if reason:
                solver_attempts.setdefault(str(reason), 0)
            if len(examples) < 5:
                examples.append({
                    "arm": row.get("arm"),
                    "dry_run": bool(row.get("dry_run")),
                    "target_xyz_m": row.get("target_xyz_m"),
                    "stage": stage,
                    "reason": reason,
                    "message": failure.get("message"),
                })
    return {
        "records": len(rows),
        "accepted": accepted,
        "refused": refused,
        "record_reasons": dict(record_reasons),
        "solver_attempts_by_reason": dict(solver_attempts),
        "stages": dict(stages),
        "by_arm": {arm: dict(counts) for arm, counts in arms.items()},
        "examples": examples,
    }


def _latest_objects(report: dict[str, Any]) -> dict[str, dict[str, Any]]:
    latest: dict[str, dict[str, Any]] = {}
    for row in report.get("measurements") or []:
        if not isinstance(row, dict) or not row.get("found"):
            continue
        match = _COLOR_RE.search(str(row.get("label", "")))
        if match:
            latest[match.group(1).lower()] = row
    return latest


def _task_geometry(report: dict[str, Any]) -> dict[str, Any]:
    task = str(report.get("task") or "")
    objects = _latest_objects(report)
    expected = [color for color in _COLORS if color in task.lower()]
    if not expected:
        expected = list(_COLORS)
    points = {
        color: row.get("center_m")
        for color, row in objects.items()
        if isinstance(row.get("center_m"), (list, tuple)) and len(row["center_m"]) >= 2
    }
    x_order = y_order = None
    spans = {}
    if all(color in points for color in expected[:3]):
        chosen = expected[:3]
        xs = [float(points[color][0]) for color in chosen]
        ys = [float(points[color][1]) for color in chosen]
        x_order = xs == sorted(xs)
        y_order = ys == sorted(ys)
        spans = {
            "world_x_m": max(xs) - min(xs),
            "world_y_m": max(ys) - min(ys),
            "world_x_residual_m": max(abs(y - sum(ys) / len(ys)) for y in ys),
        }
    requested_horizontal = bool(re.search(r"left\s+to\s+right|horizontal|from left", task, re.I))
    head_missing = [color for color, row in objects.items() if "head" not in (row.get("views") or [])]
    stale = [color for color, row in objects.items() if not row.get("current", False)]
    direction_status = "not_applicable"
    if requested_horizontal:
        direction_status = "unverified"
        if x_order is not None and spans.get("world_x_m", 0) > spans.get("world_y_m", 0) * 2:
            direction_status = "world_x_dominant_but_camera_horizontal_unverified"
    return {
        "requested": {
            "colors": expected[:3],
            "left_to_right": requested_horizontal,
            "horizontal_row": requested_horizontal,
        },
        "latest_measurements": {
            color: {
                "frame_id": row.get("frame_id"),
                "current": bool(row.get("current")),
                "center_m": row.get("center_m"),
                "views": row.get("views") or [],
                "notes": row.get("notes") or [],
            }
            for color, row in objects.items()
        },
        "world_axis_observation": {
            "order_by_world_x": x_order,
            "order_by_world_y": y_order,
            "spans": spans,
        },
        "head_camera_visibility": {
            "missing_colors": head_missing,
            "all_latest_measurements_current": not stale and bool(objects),
            "stale_colors": stale,
        },
        "direction_status": direction_status,
    }


def build_failure_attribution(report: dict[str, Any], run: Path) -> dict[str, Any]:
    """Build a detailed, evidence-linked attribution without changing control policy."""
    error_text = " ".join(str(value) for value in (
        report.get("error"), *(report.get("errors") or []),
    ) if value)
    failed_cells = _failed_cells(report, run)
    failure_kinds = Counter(_classify(row.get("error", "")) for row in failed_cells)
    if error_text:
        failure_kinds[_classify(error_text)] += 1

    end = report.get("end")
    finish = report.get("finish") or {}
    motion = {
        "end": end,
        "error": report.get("error"),
        "errors": report.get("errors") or [],
        "failed_cell_count": len(failed_cells),
        "failed_cells": failed_cells[-10:],
        "last_step": report.get("step"),
        "step_limit": report.get("step_limit"),
    }
    geometry = _task_geometry(report)
    preflight = _preflight_summary(run)
    contributors: list[dict[str, Any]] = []

    if end == "operator_stop" or report.get("console_interrupt"):
        contributors.append({
            "category": "termination",
            "code": "operator_stop",
            "severity": "primary",
            "summary_zh": "任务由操作者主动停止，系统没有收到完成信号，因此最终叠放结果未确认。",
            "evidence": {
                "end": end,
                "console_interrupt": bool(report.get("console_interrupt")),
                "operator_stop_attempted": bool(report.get("operator_stop_attempted")),
                "console_arms": report.get("console_arms") or {},
            },
        })
    elif (
        "unexpected_arm_motion" in failure_kinds
        or "unexpected left movement" in error_text.lower()
        or "unexpected right movement" in error_text.lower()
        or "unexpected arm movement" in error_text.lower()
    ):
        contributors.append({
            "category": "execution",
            "code": "unexpected_arm_motion",
            "severity": "primary",
            "summary_zh": "发送给右臂的运动命令后，反馈显示左臂出现意外运动，臂侧校验触发停止。",
            "evidence": motion,
        })
    elif end == "motion_fault" or "arrival_unconfirmed" in failure_kinds:
        contributors.append({
            "category": "execution",
            "code": "motion_fault",
            "severity": "primary",
            "summary_zh": "机械臂命令已发送，但控制器没有确认到位，任务因此停止。",
            "evidence": motion,
        })
    elif "feedback_unavailable" in failure_kinds:
        contributors.append({
            "category": "infrastructure",
            "code": "feedback_unavailable",
            "severity": "primary",
            "summary_zh": "双臂 ROS 反馈不可用，无法建立可靠的运动状态。",
            "evidence": motion,
        })
    elif failed_cells:
        contributors.append({
            "category": "runtime",
            "code": "cell_failure",
            "severity": "primary",
            "summary_zh": "模型代码单元出现错误，后续动作没有按完整流程执行。",
            "evidence": {"failed_cells": failed_cells[-10:], "failure_kinds": dict(failure_kinds)},
        })

    visibility = geometry["head_camera_visibility"]
    if visibility["missing_colors"]:
        contributors.append({
            "category": "perception",
            "code": "head_camera_visibility_loss",
            "severity": "contributor",
            "summary_zh": "部分方块的最新测量没有头部相机视图，无法用同一视角确认最终排列。",
            "evidence": visibility,
        })
    if geometry["direction_status"] in {"unverified", "world_x_dominant_but_camera_horizontal_unverified"}:
        contributors.append({
            "category": "task_geometry",
            "code": "row_direction_unverified",
            "severity": "evidence_gap",
            "summary_zh": "顺序可以从世界坐标记录推断，但没有把最终方块中心投影到头部相机并验证水平轴。",
            "evidence": geometry,
        })
    if not finish or finish.get("status") != "done":
        contributors.append({
            "category": "termination",
            "code": "no_completed_finish",
            "severity": "contributor",
            "summary_zh": "会话没有收到 status=done 的 finish，因此不能把部分动作当作任务成功。",
            "evidence": {"end": end, "finish": finish, "turns": report.get("turns")},
        })
    if report.get("task") and not (report.get("measurements") or []):
        contributors.append({
            "category": "evidence",
            "code": "no_final_scene_measurement",
            "severity": "evidence_gap",
            "summary_zh": "停止时没有保存最终场景测量，无法从日志确认两只碗是否已经稳定叠放。",
            "evidence": {"measurements": 0, "frame_id": report.get("frame_id")},
        })
    if any(not row.get("current", False) for row in report.get("measurements") or []):
        contributors.append({
            "category": "evidence",
            "code": "stale_measurements",
            "severity": "evidence_gap",
            "summary_zh": "最终测量不是当前同步帧，测量结果只能用于复盘，不能作为最终成功判定。",
            "evidence": geometry["head_camera_visibility"],
        })

    if contributors:
        primary = next((row for row in contributors if row["severity"] == "primary"), contributors[0])
        status = "failed" if primary["category"] in {"execution", "infrastructure", "runtime"} else "inconclusive"
    else:
        primary = None
        status = "passed" if report.get("ok") else "inconclusive"
    return {
        "schema_version": 1,
        "status": status,
        "primary": primary,
        "contributors": contributors,
        "failure_kinds": dict(failure_kinds),
        "motion": motion,
        "preflight": preflight,
        "task_geometry": geometry,
        "completion": {
            "ok": bool(report.get("ok")),
            "end": end,
            "finish": finish,
            "turns": report.get("turns"),
            "robot_calls": report.get("robot_calls") or {},
        },
        "evidence_files": [
            name for name in ("report.json", "cells.jsonl", "events.jsonl", "states.jsonl", "goto_preflight.jsonl")
            if (run / name).exists() or (_episode_dir(report, run) and (_episode_dir(report, run) / name).exists())
        ],
    }
