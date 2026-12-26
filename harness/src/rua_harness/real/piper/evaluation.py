"""Run PiPER sessions, observation checks, replay and model episodes."""

import argparse
import json
import os
import subprocess
import sys
import tempfile
import time
from contextlib import nullcontext
from dataclasses import asdict
from pathlib import Path

import cv2
import numpy as np

from ...kernel.host import CallFailed, Kernel
from ...runtime.card import system_prompt
from ...vision import overlay
from .calibration import ARCHIVE, selected_profile
from .client import ObserverClient, Replay
from .diagnostics import build_failure_attribution
from .model import CAMS, DEFAULT
from .session import PiPERSession
from .task_skills import TASK_SKILLS
from .transport import write_frame

CHECK_CELL = """print(robot.task)
print(robot.state())
for cam in ('head', 'left_wrist', 'right_wrist'):
    info = robot.camera(cam)
    rgb = robot.image(cam)
    assert rgb.shape == (info.height, info.width, 3) and rgb.dtype == np.uint8
    pt = robot.to_world(cam, info.center_px)
    print(cam, pt, robot.to_pixel(pt, cam) if pt.xyz is not None else None)
"""


def save_image(path, rgb):
    if not cv2.imwrite(str(path), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)):
        raise OSError(f"could not write {path}")


def operator_stop(*, receipts=False):
    """Call the verified ROS emergency-stop services after an operator interrupt."""
    source_root = Path(__file__).resolve().parents[3]
    command = (
        'set -e; source "${ROS_SETUP:-/opt/ros/humble/setup.bash}"; '
        'source "${PIPER_ROS_SETUP:-$HOME/piper_ros/install/setup.bash}"; '
        'export PYTHONPATH="$PIPER_SRC${PYTHONPATH:+:$PYTHONPATH}"; '
        'exec /usr/bin/python3 -m rua_harness.real.piper.emergency_stop both'
    )
    if receipts:
        command += " --json"
    env = os.environ.copy()
    env["ROS_LOCALHOST_ONLY"] = env.get("PIPER_LOCALHOST_ONLY", "0")
    env.pop("PYTHONPATH", None)
    env["PYTHONNOUSERSITE"] = "1"
    env["PIPER_SRC"] = str(source_root)
    return subprocess.run(
        ["bash", "-c", command], env=env, check=True, capture_output=True, text=True,
        timeout=8, start_new_session=True,
    )


def operator_stop_if_interrupted(host, report):
    """Issue the existing two-arm stop before observer teardown on Ctrl+C."""
    if (not isinstance(sys.exc_info()[1], KeyboardInterrupt) or host is None or not host.robot
            or host.feedback is None or host.feedback["read_only"] or os.getenv("ALLOW_MOTION") != "1"
            or report.get("operator_stop_attempted")):
        return
    report["operator_stop_attempted"] = True
    try:
        report["operator_stop"] = operator_stop().stdout.strip()
    except (OSError, subprocess.SubprocessError) as exc:
        report["operator_stop_error"] = str(exc)


def measurements(host):
    """Keep each saved measurement's frame distinct from the current camera frame."""
    rows = []
    for t in host.things():
        frame = next(iter(t.frame_ids.values()), None)
        row = dict(frame_id=frame, current=frame == host.meta["frame_id"], id=t.id, label=t.label,
                   found=t.found, center_m=t.center_xyz, size_m=t.size, warning=t.warning, notes=t.notes,
                   views=t.views)
        if not t.found:
            row.update(why_missing=t.why_missing)
        rows.append(row)
    return rows


def evidence(host, run, landmarks):
    host.ensure_fresh()
    meta = host.meta
    (run / "frame.json").write_text(json.dumps(meta, indent=2, allow_nan=False))
    report = dict(
        frame_id=meta["frame_id"],
        calibration_verified=meta.get("operator_verified", False),
        calibration_sha256=(meta.get("calibration") or {}).get("calibration_sha256"),
        table_z_m=meta["table_z_m"],
        skew_ms=meta["skew_ms"],
        joint_limits={s: a["in_limits"] for s, a in meta["arms"].items()},
    )
    with (run / "frame.rua").open("xb") as stream:
        write_frame(stream, meta, host.arrays)
    marks = [("world", a.at, side + " TCP") for side, a in host.controller.get_state(meta).arms.items()]
    marks += [("world", xyz, f"P{i + 1}") for i, xyz in enumerate(landmarks)]
    projections, images = {}, []
    for cam in CAMS:
        img = host.image(cam)
        save_image(run / f"{cam}.png", img)
        projections[cam] = {label: host.to_pixel(p, cam) for _, p, label in marks}
        rendered, _ = overlay.render(img, cam=cam, marks=marks, project=lambda p, cam=cam: host.to_pixel(p, cam))
        images.append(rendered)
    save_image(run / "overlay.png", overlay.side_by_side(images))
    return dict(report, projections=projections, measurements=measurements(host), landmarks=landmarks)


def run_check(args, source, run, report):
    session = PiPERSession(source, sam3=args.sam3)
    kernel = Kernel(run / "workspace", session.dispatch, proxy=session.proxy)
    attachments = report["pictures"] = []
    cells = report["cells"] = []

    def attach(kind, img, caption):
        name = f"picture-{len(attachments) + 1:03}.png"
        save_image(run / name, img)
        attachments.append(dict(image=name, caption=caption, frame_id=session.host.meta["frame_id"]))

    try:
        start = time.monotonic()
        session.open(None, None, attach)
        report["startup_ms"] = 1000 * (time.monotonic() - start)
        host = session.host
        timings = []
        skews = [host.meta["skew_ms"]]
        for _ in range(1, args.samples):
            t0 = time.monotonic()
            host.refresh()
            timings.append(1000 * (time.monotonic() - t0))
            skews.append(host.meta["skew_ms"])
        report.update(
            samples=len(skews),
            max_skew_ms=max(skews),
            refresh_p95_ms=float(np.percentile(timings, 95)) if timings else None,
        )
        card, access = session.card(None)
        report["read_only"] = access["read_only"]
        prompt = system_prompt(session.prompt_folder())
        (run / "prompt.md").write_text(prompt + "\n" + card)
        for code in args.cell or (["print(robot.state())"] if host.arms_only else [CHECK_CELL]):
            result = kernel.run(code)
            cells.append(dict(code=code, **asdict(result)))
            if result.error or result.stopped or result.restarted:
                raise RuntimeError(result.error or "cell stopped or restarted")
        if host.meta is None:
            raise RuntimeError("no valid observation after failed refresh")
        if host.robot:
            host.state()
            report.update(step=host.step, step_limit=host.step_limit)
            report["feedback"] = host.feedback
        if host.arms_only:
            (run / "frame.json").write_text(json.dumps(host.feedback, indent=2, allow_nan=False))
            report["frame_id"] = host.feedback["frame_id"]
        else:
            report.update(evidence(host, run, args.landmark))
        if host.robot:
            report["calibration_verified"] = host.feedback["operator_verified"]
            report["table_z_m"] = host.feedback["table_z_m"]
        report["sandbox"] = kernel.sandbox_note
        if args.board:
            from .board import inspect_board

            result, img = inspect_board(host.cameras, *args.board, args.square_mm)
            (run / "board.json").write_text(json.dumps(result, indent=2, allow_nan=False))
            save_image(run / "board.png", img)
            pairs = result["pairs"]
            report["board"] = dict(
                all_visible=result["all_visible"],
                pairs=pairs,
                any_median_over_20mm=any(s.get("median_mm", 0) > 20 for s in pairs.values()),
                any_p95_over_20mm=any(s.get("p95_mm", 0) > 20 for s in pairs.values()),
                depth_tolerance_mm=result["depth_tolerance_mm"],
                depth_outliers={k: len(v["depth_outlier_indices"]) for k, v in result["views"].items() if v["detected"]},
            )
        report["ok"] = True
    finally:
        operator_stop_if_interrupted(session.host, report)
        kernel.close()
        session.close()


def main():
    parser = argparse.ArgumentParser(description="PiPER robot sessions, observation and model tasks", allow_abbrev=False)
    parser.add_argument("--harness", action="store_true", help=argparse.SUPPRESS)
    parser.add_argument("--check", action="store_true", help="run a read-only observation check")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--demo", action="store_true", help="synthetic observation without ROS")
    mode.add_argument("--replay", type=Path, help="replay one recorded frame.rua")
    mode.add_argument("--config", type=Path, help="observer calibration JSON")
    mode.add_argument("--robot", action="store_true", help="read both arms and preview IK, ALLOW_MOTION=1 permits writes")
    parser.add_argument("--allow-motion", action="store_true", help="explicitly allow motion when ALLOW_MOTION=1")
    parser.add_argument("--with-cameras", action="store_true", help="include RGB-D observations in a robot session")
    parser.add_argument("--sam3", action="store_true", help="allow RGB and prompts over the local 18300 tunnel")
    parser.add_argument("--task", metavar="TASK", help="run a model episode with --robot --with-cameras --sam3")
    parser.add_argument("--task-skill", choices=TASK_SKILLS,
                        help="include a registered PiPER task skill in the initial model observation")
    parser.add_argument("--cell", action="append", help="local Fast-RUA Python cell, may be repeated")
    parser.add_argument("--samples", type=int, default=1, help="synchronized observations before code")
    parser.add_argument("--timeout", type=float, default=6.0)
    parser.add_argument(
        "--landmark", type=float, nargs=3, action="append", default=[], help="known world coordinate X Y Z in metres"
    )
    parser.add_argument("--board", nargs=2, type=int, help="checkerboard inner columns and rows")
    parser.add_argument("--square-mm", type=float, help="checkerboard square size in millimetres")
    parser.add_argument(
        "--data",
        type=Path,
        default=Path(os.environ.get("FAST_RUA_PIPER_DATA", DEFAULT.parents[3] / "fast_rua_piper_data")),
    )
    args = parser.parse_args()
    if args.allow_motion and not args.robot:
        parser.error("--allow-motion requires --robot")
    if args.with_cameras and not args.robot:
        parser.error("--with-cameras requires --robot")
    if args.task_skill and args.task is None:
        parser.error("--task-skill requires --task")
    if args.task is not None and (
        not args.task.strip() or not (args.robot and args.with_cameras and args.sam3)
        or args.cell or args.check or args.board or args.landmark or args.samples != 1
    ):
        parser.error("--task needs a task and --robot --with-cameras --sam3, without checks or local cells")
    if args.robot and args.check:
        parser.error("--robot excludes --check")
    if args.robot and not args.with_cameras and (args.sam3 or args.board or args.landmark):
        parser.error("--robot requires --with-cameras for image tools")
    if args.samples < 1 or (args.replay and args.samples != 1):
        parser.error("samples must be positive, exactly one for replay")
    if (args.board is None) != (args.square_mm is None) or (
        args.board and (not 3 <= min(args.board) <= max(args.board) <= 64 or not 0 < args.square_mm < 1000)
    ):
        parser.error("supply --board COLS ROWS (3..64) and --square-mm (0..1000) together")
    if not np.isfinite(args.landmark).all():
        parser.error("non-finite landmark")

    runs = args.data.resolve() / "runs"
    runs.mkdir(exist_ok=True, parents=True)
    run = Path(tempfile.mkdtemp(prefix="robot-" if args.robot else "observation-", dir=runs))
    mode_name = "replay" if args.replay else "demo" if args.demo else "ros"
    report = dict(run=str(run), mode=mode_name, sam3=args.sam3, task=args.task.strip() if args.task else None,
                  ok=False, read_only=True, calibration_verified=False)
    try:
        if args.replay:
            context = Replay(args.replay)
        elif args.demo:
            context = ObserverClient(demo=True, timeout=args.timeout)
        else:
            config = args.config
            if config is None:
                selected_profile(args.data)
                config = args.data / ARCHIVE
                report["profile"] = Path(ARCHIVE).parent.name
            context = ObserverClient(config=config, timeout=args.timeout, robot=args.robot,
                                     arms_only=args.robot and not args.with_cameras,
                                     allow_motion=args.allow_motion)
            if args.robot:
                context.waypoints = run / "waypoints.jsonl"

        with context if hasattr(context, "__enter__") else nullcontext(context) as source:
            if args.task is None:
                run_check(args, source, run, report)
            else:
                from .planning import run_episode
                run_episode(args, source, run, report)
    except KeyboardInterrupt:
        error = "operator stop requested"
        if (args.robot and args.allow_motion and os.getenv("ALLOW_MOTION") == "1"
                and not report.get("console_interrupt")):
            if not report.get("operator_stop_attempted"):
                report["operator_stop_attempted"] = True
                try:
                    stopped = operator_stop()
                    report["operator_stop"] = stopped.stdout.strip()
                except (OSError, subprocess.SubprocessError) as exc:
                    report["operator_stop_error"] = str(exc)
            if report.get("operator_stop_error"):
                exc = report["operator_stop_error"]
                error += f"; emergency stop failed: {exc}"
        report.update(ok=False, error=error)
    except (CallFailed, OSError, RuntimeError, ValueError, KeyError, TypeError, ImportError) as exc:
        report.update(ok=False, error=str(exc))
    try:
        report["failure_attribution"] = build_failure_attribution(report, run)
        (run / "failure_attribution.json").write_text(
            json.dumps(report["failure_attribution"], ensure_ascii=False, indent=2) + "\n"
        )
    except (OSError, TypeError, ValueError) as exc:
        report["failure_attribution_error"] = str(exc)
    raw = json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False)
    (run / "report.json").write_text(raw + "\n")
    print(raw)
    return 0 if report["ok"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
