# PiPER 双臂与 Fast-RUA Franka 真机接口对照

2026 年 12 月 20 日。以本地源码和离线验证为准。此次没有向真机发送运动、夹爪或使能指令。

**PiPER 与 Franka RoboLab 均提供 16 项公开入口。** 其中 14 个是方法，`robot.task` 和 `robot.things` 是属性。[Franka 真机启动脚本](/home/ccc/fast_rua_piper/Fast-RUA/examples/eval/eval_franka_real.sh:80) 选择 `--robolab`。PiPER 在通用双臂代理的基础上提供 `depth()` 和 `arc()`，运动时需要指定机械臂，`home()` 也可同时请求两臂依次回位。

下表以 [RoboLab 代理](/home/ccc/fast_rua_piper/Fast-RUA/harness/src/rua_harness/real/franka/robolab_proxy.py:24) 和 [PiPER 双臂代理](/home/ccc/fast_rua_piper/Fast-RUA/harness/src/rua_harness/real/piper/proxy.py:31) 为主，结合两边实际执行代码核对。传入臂名时用 `"left"` 或 `"right"`。两臂共用以左基座为原点的世界系，位置单位为米，姿态角单位为度，关节角单位为弧度。

| 入口 | Franka RoboLab | PiPER 当前行为及迁移建议 |
| --- | --- | --- |
| `robot.task` | 属性，单臂任务、起点和步数预算 | 双臂 `TaskInfo` 记录指令、两臂会话起点和共享的 `.step`、`.step_limit`、`.steps_left`。模型任务使用 `--task` 提供的指令。 |
| `state()` | 单臂状态直接访问 `.at`、`.angles`、`.holding`、`.home_mm` | 通过 `.left` 或 `.right` 选臂，`.home_dist_m` 单位为米。机器人会话读取实时反馈和共享步数，纯观测会话使用采集时状态且无动作预算。 |
| `goto()` | 单臂 TCP 路径，支持相对位移、姿态、夹爪、速度和预览，返回 `Move` | 首参为臂名。支持 `xyz`、`by`、`pitch/yaw/roll`、`grip`、`dry_run`。省略全部角度时保留上次请求的旋转矩阵。预览先检查所选臂的实时速度，再检查工作空间和终点逆解。支持 `auto/swing`，拒绝 `line` 和接触控制。`gentle` 不改变驱动速度，调用时省略 `speed`。 |
| `arc()` | 绕指定世界轴旋转抓取点与夹爪，单次不超过 180°，支持速度、夹爪和预览 | `robot.arc(arm, center, angle, *, axis='z', grip=None, dry_run=False)` 返回 `Move`。首参为臂名。预检整个圆弧的采样点，再逐段发送关节目标并确认到位。速度由驱动设置。路点间的轨迹为近似圆弧，不检查碰撞。 |
| `gripper()` | 二值指令。Robotiq 的闭合补偿与硬件相关，常规开合的 `Grip.opening` 表示请求开度 | 指定臂名，`open/1`、`close/0` 对应 0.1、0.0 m，保持六轴目标。`goal` 表示请求，`opening` 为归一化反馈，`width_m` 为驱动反馈间距。根据收拢和稳定间距推断 `holding`，缺少依据时为 `None`。 |
| `home()` | 经笛卡尔路径回到单臂会话初始 TCP，保留夹爪目标 | 默认两臂依次恢复会话起始关节，必要时先抬升。可传单臂名。用 `Homing.arms` 按臂读取毫米和角度误差。新会话会重记起点。 |
| `wait(n)` | 每步 1/15 秒，1–400 步，受剩余预算限制 | 步长、范围与预算检查相同。`wait(15)` 等待约 1 秒，同时检查两臂反馈更新。 |
| `look()` | 默认展示所有视角，刷新请求的相机 | 默认展示 `head`。普通调用刷新三路同步观测，`look("all")` 展示全部。带 `masks` 时在原帧叠图。 |
| `image(cam)` | 调用时刷新所选相机 | 返回当前帧 RGB 数组副本。动作后首次视觉调用自动更新三路 RGB-D，后续读取共享同一帧。 |
| `depth(cam)` | 读取缓存中的光轴深度，缓存失效时补采 | 默认 `head`，与对应彩色图对齐，单位米。和 RGB 一起更新。 |
| `camera(cam)` | 外部相机和腕部相机的内参与位姿 | 支持 `head`、`left_wrist`、`right_wrist`，默认 `head`。腕部 RGB 和深度变换各自使用对应时间的手臂姿态。移植时明确选择腕部相机。 |
| `to_world(cam, xy)` | 返回 `Spot`，支持深度、高度平面和双视角 | 同样支持三种模式。使用单相机原图像素。深度空洞或退化射线可能得到 `.xyz is None`。 |
| `to_pixel(xyz, cam)` | 投影到指定相机，像素保留一位小数 | 默认 `head`，保留浮点像素，画面外返回 `None`。投影不判断遮挡。 |
| `find(cam, ...)` | 接受 SAM3 文本、点或框提示，返回 `MaskList` | 支持同类输入与结果，另有像素边界和分数检查。需要相机和 SAM3。 |
| `measure(target)` | 返回 `Thing`，可以利用前一次位置重新查找 | 接受文本、当前帧掩码、像素和本会话的 Thing。首次文字测量遇到同名候选时需明确选择。重测已有 Thing 时，按外观和预计位置关联。会检查深度和多视角一致性。先看 `.found` 和 `.why_missing`，成功后再读 `.center`、`.size`。可见表面估计不能直接确定抓取点。 |
| `robot.things` | 属性。记录会话中测量过的物体，场景接收夹持和释放事件 | 属性。保留会话中的物体编号和最近测量。记录左右臂各自的夹持与释放。找不到时保留编号和失败原因，再次测量可以恢复。 |

**任务预算。** FR3 RoboLab 和 PiPER 的模型任务默认均为 2000 个动作步、60 次模型回复、1800 秒。观察、测量、读取信息和运动预览均消耗 0 个动作步。模型回复和墙钟时间单独计入各自上限。PiPER 两臂共用动作预算，`wait(n)` 消耗 n 步，已确认的运动按每段耗时乘 15 向上取整，每段至少 1 步，扣到剩余预算为零时停止后续发令。FR3 可按规划时长估算步数，PiPER 驱动没有提供这一预测，圆弧开始前按每段至少 1 步检查，后续每段发令前重新核对。

**大幅改变姿态。** 沿用 RoboLab 的操作建议。可尝试以 `pitch` 约 60° 抓取，在空旷处转至 120°–150°，优先保持在 60°–150°。插入前可相对所选臂的基座选择可达的 `yaw`，优先考虑 90°–270°。这些角度需要结合当前位姿、空间和逆解判断。反馈中的 `pitch` 为 −90° 到 90°，超过 90° 的指令会以等价的三角组合表示。

**移植 Franka 样例时先检查使用的版本。** [标准 Franka](/home/ccc/fast_rua_piper/Fast-RUA/harness/src/rua_harness/real/franka/proxy.py:16) 的 `goto` 控制末端执行器，采用 `rpy_deg` 和 `duration`，部分结果为字典，支持连续开度，等待步长为 40 ms。[Franka TCP 版](/home/ccc/fast_rua_piper/Fast-RUA/harness/src/rua_harness/real/franka/tcp.py:53) 到达后才执行显式开合。[RoboLab](/home/ccc/fast_rua_piper/Fast-RUA/harness/src/rua_harness/real/franka/robolab.py:136) 和 [PiPER](/home/ccc/fast_rua_piper/Fast-RUA/harness/src/rua_harness/real/piper/commands.py:316) 的 `goto(..., grip=...)` 在移动开始时就能改变夹爪。若要求到位后释放，应分开调用移动和开爪，先检查移动结果。

**运动前后的反馈。** [Franka 原实现](/home/ccc/fast_rua_piper/Fast-RUA/harness/src/rua_harness/real/franka/controller.py:158)要求状态帧龄小于 200 ms，空闲检查同时看 `controlling` 和关节速度。[PiPER 的实现与限制](/home/ccc/fast_rua_piper/Fast-RUA/docs/piper/OBSERVER.md:39)沿用帧龄和所选臂六轴速度绝对值均小于 0.01 rad/s 的条件。原厂驱动提供电机速度和是否到达目标点的反馈，尚无可验证的 `controlling` 等价信号。

**动作和画面的对应关系。** [PiPER 会话](/home/ccc/fast_rua_piper/Fast-RUA/harness/src/rua_harness/real/piper/host.py:120) 在实际发送 `goto`、`arc`、`home`、`gripper` 后沿用 [RoboLab 的缓存策略](/home/ccc/fast_rua_piper/Fast-RUA/harness/src/rua_harness/real/franka/robolab.py:210)。下一次视觉读取同时更新三路。每个相机的 RGB 与深度都要晚于指令结束时间。连续读取图像、深度、相机参数和投影时沿用同一帧。普通 `look()` 主动刷新。带掩码的叠图和运动预览沿用原图。`wait()` 不触发拍摄，等待外界变化后可用普通 `look()` 查看。

**跨帧定位。** [PiPER 场景](/home/ccc/fast_rua_piper/Fast-RUA/harness/src/rua_harness/real/piper/perception.py:54) 只让掩码随画面失效，为每个已测物体保留最近一次成功测量和搜索线索。换帧后用 `obj = robot.measure(obj)` 重测原编号。再次传入文字会建立新记录。[原生 RGB-D 场景](/home/ccc/fast_rua_piper/Fast-RUA/harness/src/rua_harness/vision/rgbd.py:302) 根据名称、上次位置和夹持手的 TCP 位移重新查找，只有像素提示时按预计位置查找。遮挡、外观相同或物体互换位置时，仍需检查新轮廓。物体丢失后 `.found` 为假，报告的 `center_m` 为空，`last_center_m` 与 `last_seen_frame_id` 只描述上次观测。

**模型入口。** [任务会话](/home/ccc/fast_rua_piper/Fast-RUA/harness/src/rua_harness/real/piper/planning.py:19) 使用 `--robot --with-cameras --sam3 --task`，模型通过 Python 调用表中全部 16 项。运动权限沿用本机配置与 `ALLOW_MOTION`。只读预览和实机执行使用同一任务入口。具体命令见[使用说明](/home/ccc/fast_rua_piper/Fast-RUA/docs/piper/OBSERVER.md)。

**夹爪反馈。** 全闭后若反馈间距为 30 mm，PiPER 返回 `goal=0`、`opening≈0.3`。夹持力沿用原厂默认值。`holding` 根据开度变化推断，不能区分夹到物体和机械卡阻。使用 PiPER 自己的 TCP 与开度，省略 Robotiq 的 13.6 mm 补偿。

**验证范围。** [模型回环](/home/ccc/fast_rua_piper/Fast-RUA/harness/tests/piper/test_planning.py:147) 通过 Fast-RUA 沙箱、脚本化模型回复、合成 RGB-D 和内存机械臂检查全部 16 项接口。[物体测量测试](/home/ccc/fast_rua_piper/Fast-RUA/harness/tests/piper/test_perception.py:42) 检查跨帧移动、丢失、找回、夹持与释放，[相机测试](/home/ccc/fast_rua_piper/Fast-RUA/harness/tests/piper/test_capture.py:35) 检查动作时间和同步帧的先后关系。本次未进行真机自主操作。
