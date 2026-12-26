import time
from types import SimpleNamespace

import numpy as np
import pytest
import rclpy
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import CameraInfo, Image, JointState

from rua_harness.real.piper.model import SIDES, Buffer, settings
from rua_harness.real.piper.ros import Observer, decode, streams


def image(kind="16UC1"):
    return Image(
        width=2, height=2, encoding=kind, is_bigendian=1, step=6, data=bytes.fromhex("03e8 07d0 0000 0000 03e8 0000")
    )


def test_images():
    np.testing.assert_allclose(decode("depth", image()), [[1, 2], [0, 1]])
    m = image("rgb8")
    assert decode("rgb", m)[0, 0].tolist() == [3, 232, 7]
    m.encoding = "bgr8"
    assert decode("rgb", m)[0, 0].tolist() == [7, 232, 3]
    m.encoding = "32FC1"
    with pytest.raises(ValueError):
        decode("depth", m)
    m.step = 8
    m.data = np.full(4, 0.33, ">f4").tobytes()
    np.testing.assert_allclose(decode("depth", m), 0.33)
    with pytest.raises(ValueError):
        decode("rgb", m)


def test_joint_order_and_pose():
    msg = JointState(
        name=["gripper"] + ["joint" + str(i) for i in range(6, 0, -1)], position=[0.04, 6.0, 5.0, 4.0, 3.0, 2.0, 1.0]
    )
    joints, width = decode("joint", msg)
    assert width == 0.04 and list(joints) == [1, 2, 3, 4, 5, 6]
    assert decode("joint", msg, "missing")[1] is None
    msg.position = []
    with pytest.raises(ValueError):
        decode("joint", msg)
    with pytest.raises(ValueError):
        bad = PoseStamped()
        bad.pose.orientation.w = 0.0
        decode("pose", bad)


@pytest.fixture
def robot_feedback(monkeypatch):
    cfg = settings()
    b = Buffer(cfg)
    node = SimpleNamespace(buffer=b, robot=True, statuses={}, targets={}, snapshot=lambda: b.snapshot(10.))
    monkeypatch.setattr("rua_harness.real.piper.ros.time", SimpleNamespace(monotonic=lambda: 20., time=lambda: 10.))
    for side in SIDES:
        cfg[side].update(world_base=np.eye(4), ee_tcp=np.eye(4))
        b.put(side, "pose", 9.801, np.eye(4))
        node.statuses[side] = (19.801, {"motion_status": 0})

    def receive(side, speeds, *, stamp_ns=801000000, q=0.):
        msg = JointState(name=[f"joint{i}" for i in range(6, 0, -1)] + ["gripper"],
                         position=[q]*6 + [.04], velocity=speeds)
        msg.header.stamp.sec = 9
        msg.header.stamp.nanosec = stamp_ns
        Observer.receive(node, side, "joint", msg)

    for side in SIDES:
        receive(side, [0.]*6)
    return node, receive


def test_robot_uses_same_joint_message_for_position_and_velocity(robot_feedback):
    node, receive = robot_feedback
    # Stock PiPER uses seven names and positions, but just six speeds in rad/s.
    receive("left", [-.006, .005, .004, .003, .002, .001], q=.25)
    receive("right", [.009]*6 + [5.])
    arms = Observer.arm_feedback(node, None)
    assert arms["left"]["joints"] == [.25]*6
    assert arms["left"]["joint_velocities_rad_s"] == [.001, .002, .003, .004, .005, -.006]
    assert arms["right"]["joint_velocities_rad_s"] == [.009]*6
    for key in ("joint_age_s", "pose_age_s", "status_age_s"):
        assert arms["left"][key] == pytest.approx(.199)


@pytest.mark.parametrize("speeds", [[], [0.]*5, [0.]*5 + [float("nan")], [float("inf")]*6])
def test_robot_never_reuses_old_speeds_on_invalid_feedback(robot_feedback, speeds):
    node, receive = robot_feedback
    receive("left", speeds, stamp_ns=802000000)
    with pytest.raises(ValueError, match="velocity"):
        Observer.arm_feedback(node, None)


@pytest.mark.parametrize("kind", ["joint", "pose", "status"])
def test_robot_rejects_200_ms_even_when_observer_allows_350_ms(robot_feedback, kind):
    node, receive = robot_feedback
    assert Observer.arm_feedback(node, None)["left"]["pose_stamp"] == 9.801
    if kind == "joint":
        receive("left", [0.]*6, stamp_ns=800000000)
    elif kind == "pose":
        node.buffer.data["left", "pose"].clear()
        node.buffer.put("left", "pose", 9.8, np.eye(4))
    else:
        node.statuses["left"] = (19.8, {})
    assert not node.snapshot().arms["left"].issues
    with pytest.raises(ValueError, match="left"):
        Observer.arm_feedback(node, None)


def test_robot_rejects_future_feedback(robot_feedback):
    node, receive = robot_feedback
    node.buffer.put("right", "pose", 10.001, np.eye(4))
    receive("right", [0.]*6, stamp_ns=999000000)
    with pytest.raises(ValueError, match="right"):
        Observer.arm_feedback(node, None)


def test_stricter_observer_setting_still_applies_to_status(robot_feedback):
    node, receive = robot_feedback
    node.buffer.cfg["stale_ms"] = 100
    for side in SIDES:
        receive(side, [0.]*6, stamp_ns=999000000)
        node.buffer.put(side, "pose", 9.999, np.eye(4))
    with pytest.raises(ValueError, match="arm status"):
        Observer.arm_feedback(node, None)


def test_ros_loopback(monkeypatch):
    # Only local, test-specific topic names. No connection to robot command channels.
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    cfg = settings()
    cfg["head"]["world_camera"] = np.eye(4)
    for side in SIDES:
        cfg[side].update(world_base=np.eye(4), ee_camera=np.eye(4), ee_tcp=np.eye(4))
    for group in (*SIDES, "head", "left_wrist", "right_wrist"):
        for k in ("pose", "joint", "prefix"):
            if k in cfg[group]:
                cfg[group][k] = "/observer_loopback" + cfg[group][k]
    b = Buffer(cfg)
    rclpy.init(args=[])
    node = Observer(b)
    src = rclpy.create_node("observer_test_source")
    try:
        assert len(list(node.subscriptions)) == 13
        assert not any(p.topic_name.startswith("/observer_loopback") for p in node.publishers)
        msgs = dict(
            rgb=image("rgb8"),
            depth=image(),
            info=CameraInfo(
                width=2, height=2, k=[5.0, 0.0, 1.0, 0.0, 5.0, 1.0, 0.0, 0.0, 1.0], distortion_model="plumb_bob"
            ),
            pose=PoseStamped(),
            joint=JointState(name=[f"joint{i}" for i in range(1, 7)] + ["gripper"], position=[0.0] * 6 + [0.035]),
        )
        msgs["pose"].pose.orientation.w = 1.0
        pubs = [(src.create_publisher(cls, topic, 2), msgs[kind]) for name, kind, topic, cls in streams(cfg)]
        until = time.monotonic() + 4
        while time.monotonic() < until:
            stamp = src.get_clock().now().to_msg()
            for pub, msg in pubs:
                msg.header.stamp = stamp
                msg.header.frame_id = "opt"
                pub.publish(msg)
            for _ in range(16):
                rclpy.spin_once(node, timeout_sec=0.003)
            s = node.snapshot()
            if s.ready:
                break
        assert s.ready, s
        np.testing.assert_allclose(s.views["left_wrist"].pick(1, 1), [0, 0, 1])
        assert s.arms["right"].width == 0.035
    finally:
        src.destroy_node()
        node.destroy_node()
        rclpy.shutdown()


def test_writable_observer_only_uses_joint_commands(monkeypatch):
    from piper_msgs.msg import PosCmd
    from rua_harness.real.piper.commands import Refused

    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_DOMAIN_ID", str(180 + __import__("os").getpid() % 30))
    rclpy.init(args=[])
    observer = Observer(Buffer(settings()), robot=True, arms_only=True, writable=True)
    receiver = rclpy.create_node("joint_command_test_receiver")
    messages = []
    receiver.create_subscription(JointState, "/joint_ctrl_cmd_left", messages.append, 1)
    try:
        assert observer.count_publishers("/pos_cmd_left") == 0
        q = [.03, .5, -.6, .1, .3, .2]
        observer.send("left", q, .1)
        until = time.monotonic() + 3
        while not messages and time.monotonic() < until:
            rclpy.spin_once(receiver, timeout_sec=.01)
        assert len(messages) == 1
        np.testing.assert_allclose(messages[0].position, [*q, .1])
        assert not messages[0].velocity
        receiver.create_publisher(PosCmd, "/pos_cmd_left", 1)
        with pytest.raises(Refused, match="pos_cmd_left"):
            observer.prepare("left")
    finally:
        receiver.destroy_node()
        observer.destroy_node()
        rclpy.shutdown()
