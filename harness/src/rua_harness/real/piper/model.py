"""Timestamped sensor snapshots. T_a_b maps column vectors from b to a, in metres."""

import json
from collections import defaultdict, deque
from dataclasses import dataclass, field
from pathlib import Path
from threading import Lock

import cv2
import numpy as np

CAMS = ("head", "left_wrist", "right_wrist")
SIDES = ("left", "right")
DEFAULT = Path(__file__).resolve().parents[4] / "config/piper_observer.json"
# Full-open ROS command on both arms, independent of the URDF finger travel.
OPEN_M = 0.1
# RoboLab action accounting. Independent of the ROS feedback and driver rates.
STEP_LIMIT = 2000
STEP_S = 1 / 15
MAX_WAIT = 400


def opening_fraction(width_m):
    return float(np.clip(width_m / OPEN_M, 0, 1))


def settings(path=DEFAULT):
    return validate(json.loads(Path(path).read_text()))


def validate(cfg):
    for name in ("rgbd_ms", "pose_ms", "cameras_ms", "stale_ms"):
        if not np.isfinite(cfg[name]) or cfg[name] <= 0:
            raise ValueError(name)
    if cfg["table_z_m"] is not None and not np.isfinite(cfg["table_z_m"]):
        raise ValueError("table_z_m")
    topics = [cfg[c]["prefix"] for c in CAMS]
    topics += [cfg[s][k] for s in SIDES for k in ("pose", "joint")]
    if any(not t.startswith("/") or t.endswith("/") for t in topics) or len(set(topics)) != len(topics):
        raise ValueError("必须使用不同的绝对话题名称，末尾不带 /")
    for name in ("head", *SIDES):
        keys = ("world_camera",) if name == "head" else ("world_base", "ee_camera", "ee_tcp")
        for key in keys:
            if cfg[name][key] is None:
                continue
            t = np.asarray(cfg[name][key], float)
            r = t[:3, :3] if t.ndim == 2 else None
            if (
                t.shape != (4, 4)
                or not np.isfinite(t).all()
                or not np.allclose(t[3], [0, 0, 0, 1])
                or not np.allclose(r.T @ r, np.eye(3), atol=1e-5)
                or np.linalg.det(r) < 0
            ):
                raise ValueError(f"{name}.{key} 需要 4×4 刚体变换")
            cfg[name][key] = t
    return cfg


class Lens:
    def __init__(self, width, height, k, d):
        self.size = width, height
        self.k = np.asarray(k, float).reshape(3, 3)
        self.d = np.asarray(d, float).ravel()
        if (
            min(self.size) <= 0
            or not np.isfinite(self.k).all()
            or min(self.k[0, 0], self.k[1, 1]) <= 0
            or not np.allclose(self.k[2], [0, 0, 1])
            or self.d.size not in (0, 4, 5, 8, 12, 14)
            or not np.isfinite(self.d).all()
        ):
            raise ValueError("无效相机内参")

    def world(self, uv, z, t):
        ray = cv2.undistortPoints(np.array(uv, float).reshape(1, 1, 2), self.k, self.d)
        p = t[:3, :3] @ (np.r_[ray.ravel(), 1.0] * z) + t[:3, 3]
        if not np.isfinite(p).all():
            raise ValueError("反投影失败")
        return p

    def pixel(self, xyz, t):
        p = t[:3, :3].T @ (np.asarray(xyz) - t[:3, 3])
        if p[2] <= 1e-6:
            return None
        zero = np.zeros(3)
        u, v = cv2.projectPoints(p, zero, zero, self.k, self.d)[0].ravel()
        if 0 <= u < self.size[0] and 0 <= v < self.size[1]:
            return u, v
        return None


@dataclass
class View:
    rgb: np.ndarray = None
    depth: np.ndarray = None
    lens: Lens = None
    transform: np.ndarray = None
    depth_transform: np.ndarray = None
    depth_stamp: float = None
    tcps: dict = field(default_factory=dict)
    issues: list = field(default_factory=list)
    stamp: float = None
    depth_ms: float = None
    pose_ms: dict = field(default_factory=dict)
    fps: float = 0.0

    def pick(self, u, v):
        if self.depth is None or self.lens is None or self.depth_transform is None:
            raise ValueError(" / ".join(self.issues) or "缺少标定或同步数据")
        if not (0 <= v < self.depth.shape[0] and 0 <= u < self.depth.shape[1]):
            raise ValueError("像素越界")
        z = self.depth[v, u]
        if not np.isfinite(z) or z <= 0:
            raise ValueError("该像素无有效深度")
        return self.lens.world((u, v), z, self.depth_transform)


@dataclass
class Arm:
    pose: np.ndarray
    joints: np.ndarray
    width: float
    tcp: np.ndarray
    issues: list
    pose_age_ms: float = None
    joint_age_ms: float = None


@dataclass
class Snapshot:
    now: float
    views: dict
    arms: dict
    skew_ms: float
    ready: bool
    feedback: dict = field(default_factory=dict, repr=False)


@dataclass
class Sample:
    stamp: float
    value: object
    frame: str
    joint_velocities_rad_s: list | None = None


def compose(*parts):
    if all(p is not None for p in parts):
        return np.linalg.multi_dot(parts)


class Buffer:
    """Single ROS writer and one UI reader. Images are immutable after insertion."""

    def __init__(self, cfg):
        self.cfg = cfg
        self.lock = Lock()
        self.after = 0.
        self.data = {
            (name, kind): deque(maxlen=256 if kind in ("pose", "joint") else 6)
            for names, kinds in ((CAMS, ("rgb", "depth", "info")), (SIDES, ("pose", "joint")))
            for name in names
            for kind in kinds
        }
        self.errors = {}

    def put(self, name, kind, stamp, value, frame="", *, joint_velocities_rad_s=None):
        if not np.isfinite(stamp) or stamp <= 0:
            raise ValueError("无有效时间戳")
        if stamp <= self.after:
            return
        key = name, kind
        with self.lock:
            self.errors.pop(key, None)
            self.data[key].append(Sample(stamp, value, frame, joint_velocities_rad_s))

    def error(self, name, kind, message):
        with self.lock:
            self.data[name, kind].clear()
            self.errors[name, kind] = message

    def snapshot(self, now):
        with self.lock:
            data = {k: tuple(q) for k, q in self.data.items()}
            errors = self.errors.copy()
        cfg = self.cfg
        issues = defaultdict(list)

        def fresh(sample):
            return -0.01 <= now - sample.stamp <= cfg["stale_ms"] / 1000

        def latest(name, kind):
            q = data[name, kind]
            if q and fresh(q[-1]):
                return q[-1]
            issues[name].append(kind + " " + errors.get((name, kind), "过期或时钟异常" if q else "等待数据"))

        def age(sample):
            return (now - sample.stamp) * 1000 if sample else None

        arms = {}
        for side in SIDES:
            pose, joint = latest(side, "pose"), latest(side, "joint")
            p = pose.value if pose else None
            q, width = joint.value if joint else (None, None)
            if joint and pose and abs(pose.stamp - joint.stamp) * 1000 > cfg["pose_ms"]:
                issues[side].append("关节与末端不同步")
            if joint and width is None:
                issues[side].append("缺夹爪反馈")
            c = cfg[side]
            tcp = compose(c["world_base"], p, c["ee_tcp"])
            if c["world_base"] is None or c["ee_tcp"] is None:
                issues[side].append("基座或 TCP 未标定")
            arms[side] = Arm(p, q, width, tcp, issues[side], age(pose), age(joint))

        views = {}
        for cam in CAMS:
            v = views[cam] = View(issues=issues[cam])
            color = latest(cam, "rgb")
            if color is None:
                continue
            # Allow one in-flight RGB frame while its matching depth is arriving.
            depths = [d for d in data[cam, "depth"] if fresh(d)]
            if depths and depths[-1].stamp < color.stamp - cfg["rgbd_ms"] / 1000:
                colors = data[cam, "rgb"]
                if len(colors) > 1 and fresh(colors[-2]) and color.stamp - colors[-2].stamp < 0.08:
                    if abs(colors[-2].stamp - depths[-1].stamp) <= cfg["rgbd_ms"] / 1000:
                        color = colors[-2]
            v.stamp, v.rgb = color.stamp, color.value
            stamps = data[cam, "rgb"]
            dt = stamps[-1].stamp - stamps[0].stamp
            v.fps = (len(stamps) - 1) / dt if dt > 0 else 0.0
            if depths:
                depth = min(depths, key=lambda d: abs(d.stamp - color.stamp))
                v.depth_ms = abs(depth.stamp - color.stamp) * 1000
                if v.depth_ms > cfg["rgbd_ms"]:
                    v.issues.append("RGB-D 不同步")
                elif depth.frame != color.frame or depth.value.shape != v.rgb.shape[:2]:
                    v.issues.append("深度未对齐")
                else:
                    v.depth = depth.value
                    v.depth_stamp = depth.stamp
                    if not np.any(np.isfinite(v.depth) & (v.depth > 0)):
                        v.issues.append("全帧深度无效")
            else:
                latest(cam, "depth")
            info = min(
                (i for i in data[cam, "info"] if fresh(i)), key=lambda i: abs(i.stamp - color.stamp), default=None
            )
            if info is None:
                latest(cam, "info")
            elif abs(info.stamp - color.stamp) * 1000 > cfg["rgbd_ms"]:
                v.issues.append("内参不同步")
            else:
                if info.frame == color.frame and info.value.size == v.rgb.shape[1::-1]:
                    v.lens = info.value
                else:
                    v.issues.append("内参尺寸或坐标系不符")
            if cam == "head":
                v.transform = cfg["head"]["world_camera"]
                v.depth_transform = v.transform
                if v.transform is None:
                    v.issues.append("场景外参未标定")
            for side in SIDES:
                c = cfg[side]
                poses = [p for p in data[side, "pose"] if fresh(p)]
                if cam == side + "_wrist" and v.depth_stamp is not None and poses:
                    dp = min(poses, key=lambda p: abs(p.stamp - v.depth_stamp))
                    if abs(dp.stamp - v.depth_stamp) * 1000 <= cfg["pose_ms"]:
                        v.depth_transform = compose(c["world_base"], dp.value, c["ee_camera"])
                    else:
                        v.issues.append("深度与腕部位姿不同步")
                pair = min(poses, key=lambda p: abs(p.stamp - color.stamp), default=None)
                if not pair:
                    v.issues.append(side + " 无位姿")
                    continue
                delta = v.pose_ms[side] = abs(pair.stamp - color.stamp) * 1000
                if delta > cfg["pose_ms"]:
                    v.issues.append(side + " 位姿不同步")
                    continue
                ee = compose(c["world_base"], pair.value)
                if cam == side + "_wrist":
                    v.transform = compose(ee, c["ee_camera"])
                    if v.transform is None:
                        v.issues.append("基座或手眼未标定")
                tcp = compose(ee, c["ee_tcp"])
                if tcp is not None:
                    v.tcps[side] = tcp
        times = [v.stamp for v in views.values() if v.stamp is not None]
        skew = (max(times) - min(times)) * 1000 if len(times) == 3 else None
        ready = skew is not None and skew <= cfg["cameras_ms"] and not any(issues.values())
        # The UI and the harness share a snapshot including encoder history.
        feedback = {(side, kind): tuple(x for x in data[side, kind] if fresh(x))
                    for side in SIDES for kind in ("pose", "joint")}
        return Snapshot(now, views, arms, skew, ready, feedback)
