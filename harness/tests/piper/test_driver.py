"""Isolated ROS 2 loopback through the installed PiPER callback, with no CAN object."""
import json
import os
import subprocess
import threading
from pathlib import Path
from types import SimpleNamespace

import numpy as np


def test_native_calls_through_stock_driver(tmp_path, monkeypatch):
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from piper_msgs.msg import PiperStatusMsg, PosCmd
    from scipy.spatial.transform import Rotation
    from sensor_msgs.msg import JointState

    from rua_harness.real.piper.calibration import ARCHIVE, load_models

    root = Path(__file__).resolve().parents[3]
    data = Path(os.environ["FAST_RUA_PIPER_DATA"])
    models, _ = load_models(data / ARCHIVE)
    monkeypatch.syspath_prepend(str(Path.home()/".local/lib/python3.10/site-packages"))
    from piper.piper_ctrl_single_node import PiperRosNode

    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("PIPER_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_DOMAIN_ID", str(150 + os.getpid() % 30))
    (tmp_path/"calibration").symlink_to(data/"calibration")
    rclpy.init(args=[])
    node = rclpy.create_node("offline_piper_feedback", enable_rosout=False)
    node.declare_parameter("gripper_val_mutiple", 1)
    node.declare_parameter("gripper_exist", True)
    sent = []
    commands = {}
    pubs = {}
    status = PiperStatusMsg(ctrl_mode=1)
    speeds = [.009]*6
    initial = [.03, .5, -.6, .1, .3, .2, .1]
    names = [f"joint{i}" for i in range(1, 7)] + ["gripper"]

    class MemoryArm:
        def __init__(self, side, model):
            self.side = side
            self.model = model
            self.joints = np.asarray(initial[:6], float)

        def MotionCtrl_2(self, mode, kind, speed):
            self.action = (mode, kind, int(speed))

        def JointCtrl(self, *mdeg):
            self.joints = np.array(mdeg)*.017444/1000

        def EndPoseCtrl(self, x, y, z, rx, ry, rz):
            flange = np.eye(4)
            flange[:3, 3] = np.asarray([x, y, z]) / 1e6
            flange[:3, :3] = Rotation.from_euler("xyz", np.asarray([rx, ry, rz]) / 1000, degrees=True).as_matrix()
            tcp = self.model.world_base @ flange @ self.model.ee_tcp
            self.joints = self.model.ik(tcp, self.joints)

        def GripperCtrl(self, width, force, enable, zero):
            sent.append((self.side, self.action, width, force, enable, zero, self.joints.copy()))
            commands[self.side] = [*self.joints.tolist(), width/1e6]

    def receive(msg, stub):
        PiperRosNode.joint_callback(stub, msg)

    def publish():
        for s, model in models.items():
            q = commands[s]
            stamp = node.get_clock().now().to_msg()
            gap = max(.03, q[6]*.996) if s == "right" else q[6]*.996
            feedback = JointState(name=names, position=[*q[:6], gap], velocity=speeds)
            ctrl = JointState(name=names, position=q)
            pose = PoseStamped()
            pose.header.stamp = feedback.header.stamp = ctrl.header.stamp = stamp
            flange = np.linalg.inv(model.world_base) @ model.frames(q[:6])[-1]
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = flange[:3, 3]
            rot = pose.pose.orientation
            rot.x, rot.y, rot.z, rot.w = Rotation.from_matrix(flange[:3, :3]).as_quat()
            for pub, value in zip(pubs[s], [feedback, pose, ctrl, status]):
                if s == "right" and value is ctrl:
                    continue  # standalone arm without a master command stream
                pub.publish(value)

    try:
        for side in models:
            commands[side] = initial.copy()
            stub = SimpleNamespace(piper=MemoryArm(side, models[side]), gripper_exist=True, gripper_val_mutiple=1,
                                   GetEnableFlag=lambda:True, get_logger=node.get_logger)
            node.create_subscription(JointState, "/joint_ctrl_cmd_"+side, lambda m, a=stub: receive(m,a), 1)
            node.create_subscription(PosCmd, "/pos_cmd_"+side,
                                     lambda m, a=stub: PiperRosNode.pos_callback(a, m), 1)
            pubs[side] = [node.create_publisher(typ, prefix+side, 1) for typ, prefix in (
                (JointState, "/joint_"), (PoseStamped, "/end_pose_stamped_"),
                (JointState, "/joint_states_ctrl_"), (PiperStatusMsg, "/arm_status_"))]
        node.create_timer(.01, publish)
        thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
        thread.start()
        script = root/"examples/eval/eval_piper.sh"

        def run(cell, allow):
            proc = subprocess.run([str(script), "--robot", "--data", str(tmp_path), "--cell", cell],
                                  capture_output=True, text=True, timeout=28,
                                  env=dict(os.environ, ALLOW_MOTION=str(allow)))
            assert proc.returncode == 0, (proc.stdout[-2200:], proc.stderr[-1500:])
            return json.loads(proc.stdout)

        first = run("""
s = robot.state()
assert abs(s.left.gripper-.996)<1e-6 and s.right.holding is None
assert s.step == 0 and s.steps_left == 2000
w = robot.wait(1)
assert w.steps == 1 and w.step_s == 1/15 and w.steps_left == 1999
p = robot.goto("left", by=(0,0,.002), dry_run=True)
assert p.reached and not p.moved and p.dry_run, repr(p)
assert robot.state().left.at == s.left.at
center = np.array(s.left.at) - [.22, 0, 0]
assert robot.arc("left", center, 12, dry_run=True).ok
assert robot.task.step == 1
try:
    robot.arc("left", center, 12)
except NotExecuted:
    pass
else:
    raise AssertionError("unexpected arc write access")
try:
    robot.gripper("right", "close")
except NotExecuted:
    pass
else:
    raise AssertionError("unexpected write access")
""", 0)
        assert first["read_only"] and not sent
        assert first["feedback"]["arms"]["right"]["joint_velocities_rad_s"] == [.009]*6
        speeds[-1] = -.01
        noisy = run("""
g = robot.gripper("left", "open")
assert g.goal == 1
""", 1)
        assert len(sent) == 1 and sent[0][0] == "left"
        speeds[-1] = .009
        report = run("""
s = robot.state()
assert robot.goto("left", by=(0,0,.002), gentle=True).reached
assert abs(robot.state().left.at[2] - s.left.at[2] - .002) < .0006
g = robot.gripper("right", 0)
assert g.goal == 0 and g.holding is True and abs(g.width_m-.03)<1e-6
assert abs(robot.state().right.gripper-.3)<1e-6
assert robot.home("left").ok
assert robot.state().left.home_dist_m < .0006
assert robot.gripper("right","open").goal == 1
""", 1)
        assert not report["read_only"] and report["ok"]
        assert [x[0] for x in sent[1:]] == ["left", "right", "left", "right"]
        assert [x[2] for x in sent[1:]] == [100000, 0, 100000, 100000]
        assert [x[1] for x in sent[1:]] == [(1,1,20)] * 4
        assert all(x[3:6] == (1000,1,0) for x in sent[1:])
        np.testing.assert_allclose(sent[2][-1], initial[:6], atol=.0001)
        grasp = run("""
s = robot.state()
assert s.right.goal is None and s.right.holding is None
g = robot.gripper("right", "close")
assert g.holding is True and g.goal == 0 and abs(g.width_m-.03)<1e-6
assert robot.wait(1).steps == 1
assert robot.goto("right", by=(0,0,.02)).reached
a = robot.state().right
assert a.holding is True and a.goal == 0 and abs(a.gripper-.3)<1e-6, repr(a)
assert abs(a.at[2]-s.right.at[2]-.02) < .0006
assert robot.gripper("right","open").holding is False
assert robot.state().right.holding is False
""", 1)
        assert grasp["ok"] and "holding unknown" not in grasp["cells"][0]["output"]
        rows = [json.loads(row) for row in (Path(grasp["run"]) / "waypoints.jsonl").read_text().splitlines()]
        assert [row["operation"] for row in rows] == ["gripper", "goto", "gripper"]
        assert all(row["confirmed"] for row in rows) and rows[1]["holding"]
        assert [x[2] for x in sent[5:]] == [0, 0, 100000]
        assert [x[1] for x in sent[5:]] == [(1,1,20)] * 3
        assert all(x[0] == "right" and x[3:6] == (1000,1,0) for x in sent[5:])
        arc_start = len(sent)
        swung = run("""
s = robot.state()
center = np.array(s.left.at) - [.22, 0, 0]
a = robot.arc("left", center, 12, axis="z")
assert a.ok and a.path == "arc" and a.moved
assert robot.task.step == robot.state().step == a.steps
assert a.steps_left == 2000 - a.steps
assert abs(a.at[1] - s.left.at[1] - .04574) < .001
""", 1)
        assert swung["step"] >= 3 and len(sent) > arc_start
        assert all(x[0] == "left" and x[2] == 100000 for x in sent[arc_start:]), repr(sent[arc_start:])
        before = len(sent)
        from rclpy.parameter import Parameter
        node.set_parameters([Parameter("gripper_val_mutiple", value=2)])
        run("""
try:
    robot.gripper("left", "open")
except NotExecuted as exc:
    assert "gripper_val_mutiple" in str(exc)
else:
    raise AssertionError("wrong scale")
""", 1)
        assert len(sent) == before
    finally:
        rclpy.try_shutdown()
        if "thread" in locals():
            thread.join(2)
        node.destroy_node()


def test_position_callback_uses_move_p_and_accepts_ten_centimeter_gripper(monkeypatch):
    from pathlib import Path
    from types import SimpleNamespace

    monkeypatch.syspath_prepend(str(Path.home()/".local/lib/python3.10/site-packages"))
    from piper.piper_ctrl_single_node import PiperRosNode
    from piper_msgs.msg import PosCmd

    sent = []

    class MemoryArm:
        def MotionCtrl_2(self, *args):
            sent.append(("motion", args))

        def EndPoseCtrl(self, *args):
            sent.append(("pose", args))

        def GripperCtrl(self, *args):
            sent.append(("gripper", args))

    node = SimpleNamespace(
        piper=MemoryArm(), gripper_exist=True, GetEnableFlag=lambda: True,
        get_logger=lambda: SimpleNamespace(info=lambda *_: None),
    )
    cmd = PosCmd(x=.3, y=-.2, z=.4, roll=0., pitch=0., yaw=0., gripper=.1)

    PiperRosNode.pos_callback(node, cmd)

    assert sent[0] == ("motion", (0x01, 0x00, 50))
    assert sent[1] == ("pose", (300000, -200000, 400000, 0, 0, 0))
    assert sent[2] == ("gripper", (100000, 1000, 0x01, 0))
