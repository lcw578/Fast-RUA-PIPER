"""Run a standalone ROS subscriber or an explicitly synthetic observer."""

import argparse
import json
import math
import os
import signal
import sys
import time
from contextlib import contextmanager
from pathlib import Path
from threading import Event, Thread

from .model import DEFAULT, Buffer, settings


@contextmanager
def live(cfg, *, robot=False, arms_only=False, writable=False):
    import rclpy
    from rclpy.executors import ExternalShutdownException

    from .ros import Observer, streams

    rclpy.init(args=[])
    node = None
    stop = Event()
    worker = None
    b = Buffer(cfg)

    def spin():
        try:
            while not stop.is_set() and rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.05)
        except ExternalShutdownException:
            pass

    def status():
        with b.lock:
            return {
                topic: {"received": bool(b.data[name, kind]), "error": b.errors.get((name, kind))}
                for name, kind, topic, _ in streams(cfg)
            }

    try:
        node = Observer(b, robot=robot, arms_only=arms_only, writable=writable)
        worker = Thread(target=spin)
        worker.start()
        yield node.snapshot, status, node
    finally:
        stop.set()
        if worker:
            worker.join()
        if node:
            node.destroy_node()
        rclpy.try_shutdown()


def run(args, cfg, source, status):
    if args.check:
        end = time.monotonic() + args.timeout
        while True:
            s = source()
            if s.ready or args.demo or time.monotonic() >= end:
                break
            time.sleep(0.04)
        missing = [
            f"{name}.{key}" for name in ("head", "left", "right") for key, value in cfg[name].items() if value is None
        ]
        report = {
            "mode": "demo" if args.demo else "ros",
            "ready": s.ready,
            "camera_skew_ms": s.skew_ms,
            "camera_limit_ms": cfg["cameras_ms"],
            "missing_transforms": missing,
            "streams": status(),
            "cameras": {
                name: {
                    "issues": v.issues,
                    "fps": round(v.fps, 1),
                    "stamp": v.stamp,
                    "rgbd_ms": v.depth_ms,
                    "pose_ms": v.pose_ms,
                }
                for name, v in s.views.items()
            },
            "arms": {
                name: {
                    "issues": a.issues,
                    "pose_age_ms": a.pose_age_ms,
                    "joint_age_ms": a.joint_age_ms,
                    "gripper_m": a.width,
                }
                for name, a in s.arms.items()
            },
        }
        print(json.dumps(report, ensure_ascii=False, indent=2))
        return 0 if s.ready else 2

    from PyQt5.QtWidgets import QApplication

    from .ui import Window

    if not any(os.getenv(k) for k in ("DISPLAY", "WAYLAND_DISPLAY", "QT_QPA_PLATFORM")):
        raise ValueError("没有图形显示环境，请使用 --check")
    app = QApplication([sys.argv[0]])
    window = Window(source, cfg, args.demo, args.data / "screenshots")
    window.resize(window.size().boundedTo(app.primaryScreen().availableGeometry().size() * 0.94))
    signal.signal(signal.SIGINT, lambda *_: app.quit())
    signal.signal(signal.SIGTERM, lambda *_: app.quit())
    window.show()
    return app.exec()


def main():
    # The ROS viewer runs in system Python. The harness uses its own environment.
    if sys.version_info >= (3, 11) or "--harness" in sys.argv:
        from .evaluation import main as harness_main

        return harness_main()
    parser = argparse.ArgumentParser(description="PiPER 双臂只读观测 · 默认仅订阅 ROS 2 反馈")
    parser.add_argument("--demo", action="store_true", help="只使用合成场景，离线演示")
    parser.add_argument("--config", type=Path, help="实机话题和标定 JSON")
    parser.add_argument("--check", action="store_true", help="输出 JSON 自检报告并退出")
    parser.add_argument("--timeout", type=float, default=4.0, help="自检等待秒数，默认 4")
    parser.add_argument(
        "--data", type=Path, default=Path(os.getenv("FAST_RUA_PIPER_DATA", DEFAULT.parents[3] / "fast_rua_piper_data"))
    )
    args = parser.parse_args()
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("--timeout 必须为正数")
    try:
        if args.demo:
            if args.config:
                parser.error("--demo 不读取实机配置")
            from .demo import Demo

            demo = Demo()
            return run(args, demo.cfg, demo.snapshot, dict)
        local = args.data / "calibration/piper_observer.json"
        cfg = settings(args.config or (local if local.exists() else DEFAULT))
        with live(cfg) as (source, status, _):
            return run(args, cfg, source, status)
    except (KeyError, OSError, ImportError, ValueError, TypeError, AttributeError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    sys.exit(main())
