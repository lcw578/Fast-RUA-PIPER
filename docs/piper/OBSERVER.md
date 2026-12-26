# PiPER 双臂控制、观测与回放

Fast-RUA 复用正在运行的 [piper_ros 双臂驱动](/home/ccc/piper_ros/install/piper/share/piper/launch/start_two_piper.launch.py)。CAN、使能和控制模式沿用现场操作。原厂启动文件默认两个端口都是 can0，自动使能还会发送闭爪指令。本机左右端口分别为 `can_left`、`can_right`，请沿用已核对的启动配置。Fast-RUA 不自动启动驱动。

## 用原生接口读取双臂和预览

下面的命令只订阅反馈，在同一会话里查看状态、等待两个动作步并预览左臂上移 2 mm。默认无需相机。

```bash
ALLOW_MOTION=0 /home/ccc/fast_rua_piper/Fast-RUA/examples/eval/eval_piper.sh --robot \
  --cell 'print(robot.state())' \
  --cell 'print(robot.wait(2))' \
  --cell 'print(robot.goto("left", by=(0, 0, 0.002), dry_run=True))'
```

`--robot` 使用原厂驱动的 `ROS_DOMAIN_ID`，默认 `PIPER_LOCALHOST_ONLY=0`。若驱动限制在本机，设 `PIPER_LOCALHOST_ONLY=1`。加 `--with-cameras` 可同时用三路 RGB-D。此时 `state()` 读取实时反馈，`look()` 刷新图像，已保存的投影仍对应拍摄时刻。报告保存在数据目录的 `runs/robot-*`。

| Fast-RUA 调用 | PiPER 行为 |
| --- | --- |
| `robot.state()` | 返回双臂 TCP、六关节、实测宽度 `width_m`、开度 `gripper`、已知目标 `goal` 和夹持估计 `holding` |
| `robot.goto(arm, xyz, by=…, grip=…)` | 左基座世界系，位置用米，姿态用度。支持 `auto` 和 `swing`，按关节目标执行。预览从符合速度条件的实时反馈检查末端逆解和工作空间 |
| `robot.arc(arm, center, angle, axis='z')` | 选定左臂或右臂，绕经过 `center` 的世界轴旋转抓取点及夹爪。角度非零，绝对值最多 180°。支持带符号的坐标轴、方向向量、`grip` 和 `dry_run=True` |
| `robot.gripper(arm, opening)` | 保持六轴目标。左右夹爪只接受全开（`"open"` 或 `1`，ROS 目标 `0.1`）和全闭（`"close"` 或 `0`，ROS 目标 `0.0`） |
| `robot.home(arm="both")` | 按需先抬升，再恢复本次会话初始关节角，双臂按左右顺序执行。往返测试需在同一次调用中完成 |
| `robot.wait(n)` | 每步 1/15 秒，范围 1 到 400 且不超过剩余步数，检查双臂反馈是否继续更新 |

**圆弧预览与执行**　`arc` 根据当前反馈计算整条圆弧。参考 RoboLab 逆解预检的默认采样间距，每段弧长最多 15 mm、转角最多 4°，整次最多 200 段。每段从上一个关节解出发，拒绝单关节变化超过 0.35 rad 的解。发布前检查工作空间、桌面、各采样点的逆解和关节插值中点的 TCP。以上是软件预检参数。驱动逐段接收关节目标，路点间无法保证精确圆弧。预览不检查碰撞。任一路点预检失败时整条弧都不发令。执行中若检测到脱落、反馈故障或连接中断，停止发送剩余路点。已经发出的目标仍可能执行。

**左右夹爪的实际最大开度均为 0.1 m（100 mm）**，现场已于 2026 年 12 月 19 日确认。当前 URDF 将最大开度错误地设为 0.07 m（70 mm），导致全开时模型显示的指间距偏小。判断实物能否放入夹爪时，以 100 mm 为上限，并为两侧夹指留出余量。

`goto(..., grip=...)` 和 `arc(..., grip=...)` 使用相同的两种指令。省略 `grip` 时沿用已有目标。ROS 全开目标为 0.1 m。反馈开度按 `width_m / 0.1` 限在 0 到 1，实测宽度原样保留。

**执行条件**包括显式 `ALLOW_MOTION=1`、[运动配置](/home/ccc/fast_rua_piper/fast_rua_piper_data/calibration/piper_motion.json) 允许执行且与已复核标定匹配、驱动已使能并处于 CAN 控制模式。Fast-RUA 读取原厂参数 `gripper_exist=true` 和 `gripper_val_mutiple=1`，只向所选臂的 `/joint_ctrl_cmd_left` 或 `/joint_ctrl_cmd_right` 发布完整七项位置。消息不填写 velocity 和 effort，由 piper_ros 使用自己的默认速度和夹爪力。Fast-RUA 不再增加速度限制。

原厂回调同时下发关节和夹爪目标。每侧首次调用若没有 `/joint_states_ctrl_{side}` 回读，程序使用两次更新的反馈确认起点。`gripper()` 保持实测关节角，省略 `grip` 的 `goto()`、`arc()` 以及 `home()` 保持实测开度。无需先发送初始化动作。显式 `grip` 在移动开始时生效。请在同一会话中完成夹持和搬运，重开会话不会恢复此前的夹紧指令。

**夹持反馈**由 `Grip.holding` 和 `robot.state()[arm].holding` 共同提供。完整闭合指令为 `"close"` 或 `0`。开度收窄至少 2 mm、剩余间距大于 1 mm 且在 0.5 mm 容差内稳定至少 100 ms 时，程序推测夹住了物体并返回 `True`。夹爪继续发送零开度目标，`width_m` 保留实际间距。张开到位或闭合到 1 mm 以内返回 `False`，缺少可靠记录时返回 `None`。没有收拢或张开不到位会报告未确认。开度无法区分正常夹持和机械卡阻，薄物体也可能落入空载范围。

### 运动前后的反馈顺序

对照 Fast-RUA `51f1db0` 的 [Franka 状态检查](/home/ccc/fast_rua_piper/Fast-RUA/harness/src/rua_harness/real/franka/controller.py:158) 和 [RoboLab 规划与提交](/home/ccc/fast_rua_piper/Fast-RUA/harness/src/rua_harness/real/franka/robolab_controller.py:47)，PiPER 沿用 `0.01 rad/s` 和 `200 ms` 两个基准。

1. [读取实时反馈](/home/ccc/fast_rua_piper/Fast-RUA/harness/src/rua_harness/real/piper/ros.py:121)时，双臂的关节消息、配对末端位姿和状态均须满足 `0 ≤ 帧龄 < 200 ms`，同时保留原有同步检查和更严格的本地配置。`PiperStatusMsg` 没有时间戳，状态帧龄从本机接收时算起。相机观测仍用原有配置。
2. [规划前和发布前](/home/ccc/fast_rua_piper/Fast-RUA/harness/src/rua_harness/real/piper/commands.py:193)分别检查本次操作臂，要求六轴 `max(abs(dq)) < 0.01 rad/s`。适用于 `goto`、`arc`、`gripper` 和 `home` 的各段。预览也检查起点。单独的 `state()` 和 `wait()` 仍可读取运动中的反馈。
3. 发令后继续接收运动中的反馈。PiPER 原有到位条件要求连续三组新反馈满足 TCP 位置误差 ≤ 1.5 mm、姿态误差 ≤ 0.5°、关节误差 ≤ 0.008 rad 以及夹爪和目标回读检查。小幅 `goto` 和 `arc` 分段 会进一步缩小容差。[最终确认帧](/home/ccc/fast_rua_piper/Fast-RUA/harness/src/rua_harness/real/piper/commands.py:302)还须满足六轴速度条件。发布结果不确定或到位超时后，本会话停止后续发令。

**速度的含义和限制**　[本机原厂驱动](/home/ccc/piper_ros/src/piper/piper/piper_ctrl_single_node.py:167)把 SDK 的 `motor_speed` 除以 1000 后写进 `JointState.velocity`，与 [SDK 示例](/home/ccc/.local/lib/python3.10/site-packages/piper_sdk/demo/detect_arm.py:212) 的 `rad/s` 一致。按名称取同一条消息里的六轴位置与速度，忽略夹爪速度，缺失或无效的轴速度不补零。驱动取关节位置和高速反馈时间戳的较大值，无法从该消息单独证明每轴速度的采样时刻。电机速度与 Franka 关节速度的物理等价性仍待核实。

**控制器空闲尚未核实**　[SDK 状态定义](/home/ccc/.local/lib/python3.10/site-packages/piper_sdk/piper_msgs/msg_v2/feedback/arm_feedback_status.py:101)中，`ctrl_mode=1` 表示 CAN 控制模式，`motion_status=0` 表示已到指定点。[当前驱动接口](/home/ccc/piper_ros/src/piper_msgs/msg/PiperStatusMsg.msg:1)没有提供等价于 Franka `controlling` 的字段。现有的控制源、模式和故障检查继续生效，无法据此确认硬件控制器空闲。

**动作记录**　模型任务在显式调用 `state()`、`wait()` 和成功执行非预览动作后，将双臂反馈写入任务目录的 `states.jsonl`。动作记录使用最终确认帧，含 `joints`、`joint_velocities_rad_s`、`joint_stamp`、`pose_stamp` 和各反馈帧龄。`command_issued` 是最后一段执行臂调用 ROS 发布前的主机时间，实际 CAN 发送时刻未知。可核对 `command_issued < min(joint_stamp, pose_stamp)`。多段 `home` 和 `arc` 每段都独立确认，整次调用记录最后一段的双臂反馈。

若搬运中夹爪闭到空载范围，`Move` 或 `Homing` 会返回 `dropped=True` 和提示，此时 `.ok` 为假。请结合新画面核实物体是否还在。

隔离回环覆盖了从没有目标回读的右臂开始，闭合、夹持 30 mm 模拟物体、上移 20 mm、释放的完整调用。见[原厂驱动回环测试](/home/ccc/fast_rua_piper/Fast-RUA/harness/tests/piper/test_driver.py)。实物抓取仍需另行验证。

## 让模型使用双臂与三路相机

连接已有的 Fast-RUA 模型服务和 SAM3 服务后，用 `--task` 传入任务。模型服务通过本机 48710 端口接收任务、三路起始图片和工具结果，SAM3 通过 18300 端口接收 RGB 与分割提示。下面的命令允许模型查看画面和预览逆解。

```bash
ALLOW_MOTION=0 /home/ccc/fast_rua_piper/Fast-RUA/examples/eval/eval_piper.sh \
  --robot --with-cameras --sam3 \
  --task '观察三路画面，读取左右臂 TCP，分别用 dry_run=True 预览上移 2 cm，报告结果。'
```

明确执行实机任务时，设 `ALLOW_MOTION=1` 并给出相应的任务描述。运动配置和原厂驱动满足前文的执行条件后，模型可通过持久 Python 会话自主调用[全部 16 项接口](/home/ccc/fast_rua_piper/Fast-RUA/docs/piper/FRANKA_COMPARISON.md)。

模型任务默认最多 60 次回复、1800 秒。每个 `--robot` 会话的两臂共享 2000 个动作步。`robot.task` 和 `robot.state()` 均提供 `.step`、`.step_limit`、`.steps_left`。观察、测量、读取信息和 `dry_run=True` 预览均为 0 步。`wait(n)` 消耗 n 步，`wait(15)` 约为 1 秒。每段运动从发令计时到到位确认，按 1/15 秒向上取整，至少扣 1 步，最多扣完剩余步数。计步不改变驱动频率。

在 Python 沙箱中用 `help(robot)` 查看 16 项接口的总览，用 `help(robot.goto)`、`help(robot.arc)` 等查看各方法的签名、参数和返回值。`robot.task` 和 `robot.things` 是属性，含义见总览。直接执行 `help(robot.things)` 会先读取属性，再显示返回列表的帮助。

实际运动后，首次视觉读取自动采集动作结束后的同步 RGB-D。普通 `robot.look()` 主动刷新并显示主相机，`robot.look("all")` 显示三路。带 `masks` 的叠图保留原帧。新画面会让旧掩码失效。要继续跟踪同一编号，请把上次的 `Thing` 传给 `measure`，先检查 `.found` 再使用中心坐标。

```python
obj = robot.measure("red cup")
if obj.found:
    robot.look("all")
    obj = robot.measure(obj)
    print(obj.id, obj.center if obj.found else obj.why_missing)
```

记录只在本次会话保留。物体被遮挡时可在新画面中再次传入同一对象。相似物体靠近时，用 `robot.look("all", masks=obj)` 核对找回的轮廓。报告中 `current` 表示记录来自保存的画面，`found` 表示该次测量是否成功。`ok` 表示模型按流程结束且调用记录符合要求，`success` 保留为空，实物任务成败需根据结果确认。

## Fast-RUA 观测与回放

使用 [eval_piper.sh](/home/ccc/fast_rua_piper/Fast-RUA/examples/eval/eval_piper.sh) 运行观测、自检和只读分析。离线演示使用合成场景。实时观测使用已有的 ROS 驱动、三路相机和已归档的联合标定。单次调用默认把报告和观测帧写入数据目录的 `runs/observation-*`。

```bash
cd /home/ccc/fast_rua_piper/Fast-RUA
./examples/eval/eval_piper.sh --demo --check
./examples/eval/eval_piper.sh --cell 'print(robot.state())'
```

用 `--replay` 指向已保存的 `frame.rua` 可离线复查同一帧。回放和普通观测会话调用运动方法时返回 `NotExecuted`。

## 独立观测窗口

在项目根目录执行，三个命令按需要单独运行。

```bash
cd /home/ccc/fast_rua_piper/Fast-RUA
./harness/scripts/piper_observer.sh --demo
./harness/scripts/piper_observer.sh --check --timeout 5
./harness/scripts/piper_observer.sh
```

- 演示用合成桌面、两条固定的虚拟末端和变化的夹爪开度。三色方块红、蓝、黄分别高 48、70、35 mm。演示与实机不混用配置或数据。
- 自检只向终端输出 JSON。退出码 0 表示采样时数据和变换齐全且时间差在阈值内，2 表示未就绪或参数错误。先看 streams 中的 received 和 error，再看 cameras、arms、missing_transforms。数据齐全不能证明标定准确。
- 窗口左键点彩色或深度图会自动冻结全部画面，按原图像素读取光轴深度。空洞、无效深度或缺少必要变换时拒绝输出世界点。继续点击其他视角中同一个物理点，界面显示各点间最大欧氏距离。每个视角只保留最后一点，深度时间偏差超限时暂停比较。空格继续并清除测量。S 保存当前窗口到数据目录的 screenshots 下。关闭窗口或 Ctrl+C 退出。
- 标注 W 为世界原点，L TCP、R TCP 为工具中心。坐标轴 X 红、Y 绿、Z 蓝。图外或在相机后方的点不画，投影不判断遮挡。彩色和深度图的像素一一对应，黑色为无效深度。

启动脚本固定使用系统 /usr/bin/python3，依赖 NumPy、OpenCV、SciPy、PyQt5，实机模式还需要 Humble 的 rclpy、sensor_msgs、geometry_msgs。当前电脑已有这些依赖。无需激活 Conda。程序不安装或启动上游驱动，不要求自定义 PiPER 消息、MoveIt、GPU 或模型进程。

## 现场配置

配置优先级从高到低为命令行 --config、数据目录 calibration/piper_observer.json、仓库内的 [配置模板](../../harness/config/piper_observer.json)。更换数据目录用 --data 或 FAST_RUA_PIPER_DATA。首次配置可执行下列命令，不覆盖已有标定。

```bash
cd /home/ccc/fast_rua_piper/Fast-RUA
cp -n harness/config/piper_observer.json ../fast_rua_piper_data/calibration/piper_observer.json
source /opt/ros/humble/setup.bash
ros2 topic list -t
```

按现场实际话题修改副本并重启。每台相机需按实物序列号绑定角色，检查图像确实来自对应相机。程序不能从话题名推断序列号。

| 角色 | 默认前缀或话题 |
| --- | --- |
| 场景 head | /dualpiper/middle_camera |
| 左腕 left_wrist | /dualpiper/left_camera |
| 右腕 right_wrist | /dualpiper/right_camera |
| 左臂 | /end_pose_stamped_left 和 /joint_left |
| 右臂 | /end_pose_stamped_right 和 /joint_right |

相机前缀下订阅 color/image_raw、aligned_depth_to_color/image_raw、color/camera_info。要求启用深度向彩色对齐，三者有相同光学 frame_id 和分辨率，彩色为 rgb8 或 bgr8，深度为 16UC1 毫米或 32FC1 米。图像采用彩色 CameraInfo 的 K 和 D，支持 plumb_bob 与 rational_polynomial。相机内参必须随帧发布。机械臂读取 geometry_msgs/PoseStamped 和 sensor_msgs/JointState，按 joint1 到 joint6 和可配置的 gripper 名称取值。夹爪开度取 position 的米值，不能据此判断夹持力或抓取成功。

### 坐标变换

所有非空变换都为 4×4 JSON 行数组，右手系、列向量、平移用米，底行为 [0,0,0,1]。T_a_b 把 b 系坐标映入 a 系。当前世界系以左基座为原点，X 向前、Y 向左、Z 向上，光学坐标 X 向右、Y 向下、Z 向前。实际世界系由标定定义。

| 字段 | 标定含义 |
| --- | --- |
| head.world_camera | 从场景彩色光学系到世界系 |
| left / right 各自的 world_base | 从对应机械臂基座到世界系 |
| left / right 各自的 ee_camera | 从腕部彩色光学系到该臂反馈末端系 |
| left / right 各自的 ee_tcp | 从工具中心系到该臂反馈末端系 |
| table_z_m | 可选。世界系中水平桌面的 Z，用于显示相对高度 |

驱动带时间戳的 pose 作为 T_base_ee。先核对驱动反馈对应的物理坐标系。如果它已包含工具偏置，不要重复叠加。只有确认两个坐标系重合才可使用单位阵。未测量项保留 null。独立窗口直接使用驱动位姿。Fast-RUA 会话会用 URDF 正解核对末端反馈。

```text
T_world_wrist(t) = T_world_base @ T_base_ee(t) @ T_ee_camera
T_world_tcp(t)   = T_world_base @ T_base_ee(t) @ T_ee_tcp
```

画面投影按彩色时间戳取最近的双臂反馈，腕部反投影按深度时间戳另取最近反馈。深度先按内参和畸变还原光学点，再变换至世界系。臂面板显示最新反馈，RPY 为固定轴 X、Y、Z 欧拉角，单位为度，接近俯仰 ±90° 时欧拉角不唯一。几何计算全程使用矩阵。

### 时间和精度验收

所有消息须使用与主机一致的 ROS 实时时钟。默认 RGB 与深度、内参各允许 20 ms，图像与位姿、同臂关节与当前位姿允许 40 ms，三机彩色时间跨度允许 50 ms，帧龄上限 350 ms。阈值是调试起点。界面基于消息时间配对并监测偏差，无法消除曝光时差或驱动时间戳误差。鼠标悬停可查看详细诊断。相机独立刷新，部分缺失时其他视角仍可用。

1. 逐个确认三机图像、深度、帧率、左右手身份和反馈开度。断流后确认相应数据过期，禁止依赖冻结画面判断实时状态。
2. 采用静止场景，在工作区中心和边角选择独立实测点，先核对场景相机的 XY 和桌面 Z。建议初验桌面误差不超过 10 mm。
3. 对准同一物理标记比较各视角，初验最大差建议 10–20 mm 以内。观察 TCP 标记与实物中心的偏差，初验建议 5–10 px 以内。应覆盖不同腕部姿态，避免只在一个姿态吻合。工程目标需结合任务细化。
4. 手眼或时间异常时先核对左右绑定、毫米与米、矩阵方向、光学系、末端定义及时间戳。多相机彼此接近也可能有共同的世界系偏差，需用外部量具独立复核。

## 回归测试

系统 Python 运行 ROS 和运动学测试。Harness 环境运行接口、视觉、提示词和模型任务的离线测试。

```bash
cd /home/ccc/fast_rua_piper/Fast-RUA
source /opt/ros/humble/setup.bash
source /home/ccc/piper_ros/install/setup.bash
source harness/config/piper.env.sh
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 ALLOW_MOTION=0
export QT_QPA_PLATFORM=offscreen ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=138 OPENBLAS_NUM_THREADS=1
/usr/bin/python3 -m pytest -q -p no:cacheprovider harness/tests/piper/test_{cli,model,ui,kinematics,capture,ros,transport,commands,driver}.py
PYTHONPATH="$PWD/harness/src" "$FAST_RUA_PIPER_HARNESS_ENV/bin/python" -m pytest -q -p no:cacheprovider harness/tests/piper/test_{observation,perception,cloud_probe,planning,prompt,help}.py
```

[驱动回环测试](/home/ccc/fast_rua_piper/Fast-RUA/harness/tests/piper/test_driver.py) 在独立本机 ROS 域内使用原厂话题和回调，设备由内存对象代替。观测回环使用 `/observer_loopback` 前缀。两者均无需启动硬件。
