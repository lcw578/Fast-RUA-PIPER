"""Subscribe to PiPER feedback and optionally publish to the stock joint topics."""

import time
from functools import partial
from threading import Event

import numpy as np
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image, JointState

from .model import CAMS, OPEN_M, SIDES, Lens

MAX_STATE_AGE_S = .2  # Fast-RUA Franka DroidController.snapshot


def _joint_velocities(msg):
    # piper_ros already converts motor_speed to rad/s. Gripper speed is absent.
    by_name = dict(zip(msg.name, msg.velocity))
    dq = [by_name.get(f"joint{i}") for i in range(1, 7)]
    if len(msg.velocity) > len(msg.name) or None in dq or not np.isfinite(dq).all():
        raise ValueError("invalid joint velocity feedback")
    return dq


def streams(cfg):
    for name in CAMS:
        prefix = cfg[name]["prefix"]
        yield name, "rgb", prefix + "/color/image_raw", Image
        yield name, "depth", prefix + "/aligned_depth_to_color/image_raw", Image
        yield name, "info", prefix + "/color/camera_info", CameraInfo
    for name in SIDES:
        yield name, "pose", cfg[name]["pose"], PoseStamped
        yield name, "joint", cfg[name]["joint"], JointState


def decode(kind, msg, gripper="gripper"):
    if kind == "pose":
        p, q = msg.pose.position, msg.pose.orientation
        t = np.eye(4)
        t[:3, 3] = p.x, p.y, p.z
        quat = [q.x, q.y, q.z, q.w]
        if not np.isfinite(t).all() or not np.isclose(np.linalg.norm(quat), 1.0, atol=0.01):
            raise ValueError("无效末端位姿")
        t[:3, :3] = Rotation.from_quat(quat).as_matrix()
        return t
    if kind == "joint":
        values = dict(zip(msg.name, msg.position))
        if len(values) != len(msg.name) or len(msg.name) != len(msg.position):
            raise ValueError("关节名称或数量错误")
        joints = np.asarray([values[f"joint{i}"] for i in range(1, 7)])
        width = values.get(gripper)
        if not np.isfinite(joints).all() or (width is not None and not np.isfinite(width)):
            raise ValueError("无效关节反馈")
        return joints, width
    if kind == "info":
        if msg.distortion_model not in ("plumb_bob", "rational_polynomial") and (msg.distortion_model or any(msg.d)):
            raise ValueError("不支持的畸变模型 " + msg.distortion_model)
        return Lens(msg.width, msg.height, msg.k, msg.d)

    h, w, stride = msg.height, msg.width, msg.step
    enc = msg.encoding
    if kind == "rgb" and enc in ("rgb8", "bgr8"):
        dtype, channels = np.dtype("u1"), 3
    elif kind == "depth" and enc in ("16UC1", "32FC1"):
        dtype = np.dtype((">" if msg.is_bigendian else "<") + ("u2" if enc == "16UC1" else "f4"))
        channels = 1
    else:
        raise ValueError("不支持的图像编码 " + enc)
    size = dtype.itemsize
    if min(h, w) <= 0 or stride < w * channels * size or len(msg.data) != h * stride:
        raise ValueError("图像行宽或长度错误")
    a = np.ndarray((h, w, channels), dtype=dtype, buffer=msg.data, strides=(stride, channels * size, size))
    if channels == 3:
        return (a if enc == "rgb8" else a[:, :, ::-1]).copy()
    z = a[:, :, 0].astype(np.float32)
    if enc == "16UC1":
        z *= 0.001
    return z


class Observer(Node):
    def __init__(self, buffer, *, cameras_only=False, robot=False, arms_only=False, writable=False):
        super().__init__("piper_observer", enable_rosout=False, start_parameter_services=False)
        self.buffer = buffer
        self.robot = robot
        for name, kind, topic, cls in streams(buffer.cfg):
            if (cameras_only and name not in CAMS) or (arms_only and name in CAMS):
                continue
            self.create_subscription(cls, topic, partial(self.receive, name, kind), qos_profile_sensor_data)

        if robot:
            from piper_msgs.msg import PiperStatusMsg

            self.targets, self.statuses, self.outputs = {}, {}, {}
            for side in SIDES:
                self.create_subscription(PiperStatusMsg, "/arm_status_" + side,
                                         partial(self._status, side), qos_profile_sensor_data)
                self.create_subscription(JointState, "/joint_states_ctrl_" + side,
                                         partial(self._target, side), qos_profile_sensor_data)
                if writable:
                    self.outputs[side] = self.create_publisher(JointState, "/joint_ctrl_cmd_" + side, 1)

    def receive(self, name, kind, msg):
        try:
            t = msg.header.stamp
            frame = msg.header.frame_id
            if name in CAMS and not frame:
                raise ValueError("缺少光学坐标系")
            value = decode(kind, msg, self.buffer.cfg[name].get("gripper", "gripper"))
            dq = _joint_velocities(msg) if self.robot and kind == "joint" else None
            self.buffer.put(name, kind, t.sec + t.nanosec * 1e-9, value, frame, joint_velocities_rad_s=dq)
        except (ValueError, KeyError, TypeError, BufferError) as exc:
            self.buffer.error(name, kind, str(exc))

    def snapshot(self):
        return self.buffer.snapshot(self.get_clock().now().nanoseconds * 1e-9)

    def arm_feedback(self, models):
        """One pair of fresh encoder/pose samples independent of camera delivery."""
        from .capture import _arm

        stream_ttl = self.buffer.cfg["stale_ms"]/1000

        def age(side, kind, stamp, now):
            if not now - MAX_STATE_AGE_S < stamp <= now or stamp < now - stream_ttl:
                raise ValueError(f"{side}: no fresh {kind} (age {now-stamp:.6f} s)")
            return now - stamp

        snap = self.snapshot()
        arms = {}
        for side in SIDES:
            if snap.arms[side].issues:
                raise ValueError(f"{side}: {snap.arms[side].issues}")
            data = _arm(snap, self.buffer.cfg, models, side)
            data["joint_age_s"] = age(side, "joint", data["joint_stamp"], snap.now)
            data["pose_age_s"] = age(side, "pose", data["pose_stamp"], snap.now)
            data["joint_velocities_rad_s"] = snap.feedback[side, "joint"][-1].joint_velocities_rad_s
            # PiperStatusMsg has no header. Only its local receipt time is available.
            status = self.statuses.get(side)
            if not status:
                raise ValueError(f"{side}: no fresh arm status")
            data["status_age_s"] = age(side, "arm status", status[0], time.monotonic())
            data.update(status[1])
            # A stationary target can have an old command stamp, but its stream must be live.
            received, target = self.targets.get(side, (0., None))
            data["control_received"] = received
            data["control"] = target if 0 <= time.time()-received <= stream_ttl else None
            arms[side] = data
        return arms

    def _status(self, side, msg):
        self.statuses[side] = time.monotonic(), {
            key: getattr(msg, key) for key in
            ("ctrl_mode", "arm_status", "teach_status", "motion_status", "err_code")
        }

    def _target(self, side, msg):
        # The stock driver's command echo carries a command timestamp, not a sensor timestamp.
        try:
            q, width = decode("joint", msg)
            stamp = msg.header.stamp
            if width is None or not 0 <= width <= OPEN_M or not (stamp.sec or stamp.nanosec):
                raise ValueError("uninitialised target")
            self.targets[side] = time.time(), [*q.tolist(), width]
        except (KeyError, TypeError, ValueError):
            self.targets.pop(side, None)

    def _check_driver(self, side, endpoint):
        from rcl_interfaces.srv import GetParameters

        from .commands import Refused

        driver = endpoint.node_namespace.rstrip("/") + "/" + endpoint.node_name
        if endpoint.node_name in ("", "_NODE_NAME_UNKNOWN_"):
            # Fast DDS can omit endpoint node identity. Resolve through the
            # confirmed names used by piper_ros start_two_piper.launch.py.
            driver = f"/piper_{side}_ctrl_node"
        client = self.create_client(GetParameters, driver + "/get_parameters")
        try:
            if not client.wait_for_service(timeout_sec=1.):
                raise Refused(f"cannot read {driver} gripper parameters")
            ready = Event()
            request = GetParameters.Request(names=["gripper_val_mutiple", "gripper_exist"])
            result = client.call_async(request)
            result.add_done_callback(lambda _: ready.set())
            if not ready.wait(1.) or result.exception() or result.result() is None:
                raise Refused(f"no gripper parameters from {driver}")
            values = result.result().values
            if len(values) != 2 or values[0].integer_value != 1 or not values[1].bool_value:
                raise Refused(f"{driver} requires gripper_val_mutiple=1 and gripper_exist=true")
        finally:
            self.destroy_client(client)

    def prepare(self, side):
        from .commands import Refused

        pub = self.outputs[side]
        end = time.monotonic() + 1.0
        while True:
            subs = self.get_subscriptions_info_by_topic(pub.topic_name)
            if len(subs) == 1 and self.count_publishers(pub.topic_name) == 1:
                break
            if time.monotonic() >= end:
                raise Refused(f"expected one driver and one command source on {pub.topic_name}")
            time.sleep(.02)
        if len(subs) != 1 or self.count_publishers(pub.topic_name) != 1:
            raise Refused(f"expected one driver and one command source on {pub.topic_name}")
        if self.count_publishers("/pos_cmd_" + side) != 0:
            raise Refused(f"another position command source on /pos_cmd_{side}")
        self._check_driver(side, subs[0])

    def send(self, side, q, width):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = [f"joint{i}" for i in range(1, 7)] + ["gripper"]
        msg.position = [*map(float, q), float(width)]
        # Leave velocity and effort empty. The current piper_ros joint_callback
        # maps an empty velocity array to MotionCtrl_2(..., 20), and uses its
        # native gripper-effort default.
        self.outputs[side].publish(msg)
