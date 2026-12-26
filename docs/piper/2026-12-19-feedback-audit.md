# PiPER 左臂的速度波动与控制器空闲信号

2026 年 12 月 19 日，上海时间。对照 Fast-RUA `51f1db0`，主机运行 `piper_ros` 的 Humble 版本 `4de4f69` 和 `piper_sdk 0.6.1`。只读采样与离线复算。未改变阈值、控制模式或使能状态，未启动驱动。

**定位结果**　速度波动已经存在于 PiPER 的 CAN 电机反馈里。两次采样的 72,000 个速度值，从 CAN 解析到 ROS 再到 Fast-RUA 全部一致。现有接口没有提供可核实的 Franka `controlling` 等价信号。继续保留 `0.01 rad/s` 与 `200 ms` 作为对照，不能据此宣称两套控制器已经完全对齐。

## 左臂两次独立采样

| 上海时间 | ROS 关节帧 | 任一轴速度绝对值 ≥ 0.01 rad/s | 其中涉及 J4 或 J5 | 关节消息接收时最大帧龄 |
| --- | ---: | ---: | ---: | ---: |
| 20:18:44 至 20:19:14 | 6,000 | 3,117（51.95%） | 3,030 | 3.18 ms |
| 20:26:00 至 20:26:30 | 6,000 | 2,774（46.23%） | 2,745 | 2.52 ms |
| 合计 | 12,000 | 5,891（49.09%） | 5,775（占未通过帧的 98.03%） | 3.18 ms |

表中比例按单帧计算，无法据此估算实际动作拒绝率。两轮均未发动作。关节角报文 `0x2A5–0x2A7` 六轴全零，末端位姿报文也没有变化。两轮的 12,003 条 ROS 状态消息均为 CAN 控制、MOVE J、已到点、无示教、无错误。六轴驱动器使能位均为 1。两侧接口 TX 计数增量均为零，左侧未增加丢帧或接收错误。

![各轴超限比例和第一轮前 300 ms 的 J5 反馈](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/feedback-audit-20261219-WLX9YBEL/feedback.png)

| 轴 | J1 | J2 | J3 | J4 | J5 | J6 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 触及或超过阈值的帧数 | 0 | 40 | 172 | 1,899 | 4,663 | 54 |
| 速度绝对值峰值（rad/s） | 0 | 0.034 | 0.040 | 0.343 | 0.210 | 0.157 |

同一帧可有多个轴同时触及阈值。J5 频率最高，J4 峰值最大。

## 波动在哪一层出现

1. [原厂驱动](/home/ccc/piper_ros/src/piper/piper/piper_ctrl_single_node.py:166)分别取关节角和高速电机反馈。前者来自 `0x2A5–0x2A7`，后者来自 `0x251–0x256`。按 [SDK 协议](/home/ccc/.local/lib/python3.10/site-packages/piper_sdk/piper_msgs/msg_v2/feedback/arm_feedback_high_spd.py:28)，前两字节为有符号电机速度，单位 0.001 rad/s。驱动已除以 1000。第一轮 J4 峰值的报文为 `254#0157FF4E00000001`，速度原码 `0x0157 = 343`，ROS 与 Fast-RUA 均读到 0.343 rad/s。
2. 独立按大端有符号整数解码两轮 72,012 条高速报文，与[本机 SDK 解析器](/home/ccc/.local/lib/python3.10/site-packages/piper_sdk/protocol/protocol_v2/piper_protocol_v2.py:120)的速度、电流及位置原码逐条相符。每轮有 6,001 组六轴 CAN 反馈和 6,000 条 ROS 消息。每条 ROS 的时间戳按最近的第六轴报文配对，最大差小于 1.2 微秒，无重复配对。每轮末尾各多一组 CAN 帧，未计入 ROS 统计。
3. 离线调用实际的 [速度读取](/home/ccc/fast_rua_piper/Fast-RUA/harness/src/rua_harness/real/piper/ros.py:19)和[速度判定](/home/ccc/fast_rua_piper/Fast-RUA/harness/src/rua_harness/real/piper/commands.py:54)，逐帧对照原码绝对值是否全部小于 10。12,000 帧判定完全相同。本次可以排除 ROS 二次缩放、轴顺序、SDK 有符号解析和 Fast-RUA 比较逻辑导致这些峰值。驱动给多个反馈共用一个时间戳，无法证明各轴内部采样完全同步。
4. 单独比较每轮相邻 CAN 帧，共 12,000 对。J5 电机位置原码只在 `-8` 与 `-9` 间切换。原码切换时 2,832 / 3,570 对触及速度阈值（79.3%），未切换时 1,832 / 8,430 对也触及阈值（21.7%）。前者中 2,822 对的速度与原码变化同向。**这说明二者相关。仅凭这些报文无法区分真实微动、编码器量化和驱动器内部速度估计的影响。** 无证据支持把电机速度直接换算成 Franka 的关节输出速度，也无法证明零关节角变化意味着物理静止。

[历史 ROS 记录](/home/ccc/robo_orchard_data_recorder/example/rosbag2_2026_05_11-12_51_54/metadata.yaml:41)的离线检查显示，另一组关节位置读数不变时左臂 2,050 帧中有 2 帧触及阈值，右臂 2,049 帧中没有。姿态、使能、负载、固件和记录链路未能逐项匹配，因而这组数据仅作背景，不能推断本次两臂差异或调整阈值。

## 为什么仍然不能确认控制器空闲

[Fast-RUA](/home/ccc/fast_rua_piper/Fast-RUA/harness/src/rua_harness/real/franka/controller.py:158)在控制服务提供的 `controlling` 之外还独立检查速度。[PiPER 的状态消息](/home/ccc/piper_ros/src/piper_msgs/msg/PiperStatusMsg.msg:1)和已运行的左臂节点仅提供状态、使能服务及参数等接口，未发现等价的控制任务占用标志。

- [SDK 状态定义](/home/ccc/.local/lib/python3.10/site-packages/piper_sdk/piper_msgs/msg_v2/feedback/arm_feedback_status.py:101)中，`ctrl_mode=1` 表示 CAN 模式，`arm_status=0` 表示正常，`motion_status=0` 表示到达指定点位。驱动使能位表示电机使能。
- [厂商 pyAgxArm 参考版本和出处](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/feedback-audit-20261219-WLX9YBEL/sources.json)的 `move_j` 示例用 `motion_status` 等待到点。维护者在 #62 中也提示，发令后立即读取可能得到上一条缓存状态。示例没有把到点定义为控制器空闲，本次没有引入示例里的固定延时。
- 本机的[历史快照一](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-k0a7txci/report.json:103)和[历史快照二](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-kcumai_7/report.json:103)相隔约 37 秒，六个关节角相同，均显示 `motion_status=1`。两个快照不足以断言中间状态。既有 ROS 发布者检查只能发现可见的控制源冲突。

## 右臂和剩余证据

[右臂驱动日志](/home/ccc/.ros/log/python3_385622_1797665384716.log:59)在 16:51:17 报 `can_right is loss` 后退出，[启动日志](/home/ccc/.ros/log/2026-12-19-07-29-44-398103-ccc-385618/launch.log:5)记录了进程退出。[SDK 监测代码](/home/ccc/.local/lib/python3.10/site-packages/piper_sdk/interface/piper_interface_v2.py:1652)在队列内连续五次 CAN 帧率统计为零时判异常。两次采样中 `can_right` 接口均为 UP，RX 增量为零，右臂没有 ROS 发布者。丢失原因和当前使能情况未知。双臂实时调用仍缺右臂反馈。[现有驱动启动流程](/home/ccc/piper_ros/src/piper/piper/piper_ctrl_single_node.py:94)会在自动使能时发出使能与夹爪命令，本次未重启。

下一步需要厂商针对现场固件确认 `0x251–0x256` 的速度参考轴、估计方法、保持位置时允许的波动范围，以及是否有任务运行或控制占用信号。若要判明实际微动，需要同步独立的关节输出端测量。现有结果不支持修改阈值、按假定减速比换算、增加滤波或用到点信号代替空闲。

## 复核数据

[第一轮统计](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/feedback-audit-20261219-WLX9YBEL/metrics.json) · [第二轮统计](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/feedback-audit-20261219-WLX9YBEL/repeat/metrics.json) · [原始文件校验清单](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/feedback-audit-20261219-WLX9YBEL/records.sha256) · [采集脚本](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/feedback-audit-20261219-WLX9YBEL/collect.py) · [离线复算脚本](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/feedback-audit-20261219-WLX9YBEL/verify.sh)

下列命令只读取已保存的报文并重新生成指标和图，不连接机械臂。

```bash
bash /home/ccc/fast_rua_piper/fast_rua_piper_data/runs/feedback-audit-20261219-WLX9YBEL/verify.sh
```
