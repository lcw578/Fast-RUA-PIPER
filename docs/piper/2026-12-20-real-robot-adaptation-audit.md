# Fast-RUA PiPER 适配审查

审查日期为 2026-12-20。

对照文件是本地 docs/real_robot_adaptation.md 和项目根目录的
/home/ccc/fast_rua_piper/AGENT.md。本轮只执行最小对齐，未新增控制器检查、速度限制、路径保护、进程锁、停止映射或其他硬件保护语义。

## 本轮已经完成

1. **模型 API 已包含 arc**

   PiPER 的 proxy.py、host.py、server.py 和 commands.py 已有 arc 路径。它使用现有的关节路径分段逻辑，保留当前结果和反馈语义。本轮没有改动该运动逻辑。

2. **新增显式 --allow-motion 入口**

   evaluation.py、client.py 和 server.py 现在传递显式 --allow-motion。默认值仍然是只读。实际写入仍同时依赖原有的 ALLOW_MOTION=1 与 piper_motion.json 中的现有配置条件。

3. **评估脚本默认只读检查**

   /home/ccc/fast_rua_piper/Fast-RUA/examples/eval/eval_piper.sh 在 ALLOW_MOTION 不是 1 时自动加入 --check。ALLOW_MOTION=1 不会自动添加任务或硬件动作，只会在调用方已经选择 --robot 时补充 --allow-motion。

4. **提示词文件契约已补齐**

   已创建以下文件

   - /home/ccc/fast_rua_piper/Fast-RUA/harness/prompts/piper/01-world.robolab.md
   - /home/ccc/fast_rua_piper/Fast-RUA/harness/prompts/piper/02-seeing.robolab.md

   文件来自 Franka 模板，并只替换了已能从 PiPER 现有实现确认的双臂、世界坐标系、相机名称和 PiPER API 描述。未核实的 TCP、相机分辨率和夹爪参数没有伪造。

5. **配置模板增加了声明性字段**

   /home/ccc/fast_rua_piper/Fast-RUA/harness/config/piper.example.json 增加了机器人拓扑、接口、夹爪、相机、世界坐标系、工作区、桌高和 bring-up 速度字段。没有硬件资料的字段保持为 null，没有改变现有配置校验行为。

6. **现有时间反馈基准保持不变**

   现有 0.01 rad/s 和 200 ms 逻辑没有修改。arc 的步进、命令反馈和运动前后处理也没有重写。

## 仍未完全对齐的内容

以下内容是上游文档或 AGENT.md 的要求，但本轮没有实现。原因是它们会新增硬件语义或保护行为，与“只做最小对齐”的范围冲突。

### 1. 控制器级安全栏仍未收敛到 controller.py

当前 allow_motion 和 calibration_review 仍主要在 server.py，工作区、桌面和静止反馈逻辑仍在现有 PiPER 运动代码中。controller.py 还不是上游文档所描述的统一硬件控制器。

解决方案需要先确定 PiPER 官方控制接口和实际硬件语义，再决定是否把现有逻辑收敛到控制器层。本轮不移动这些逻辑。

### 2. fcntl.flock 单进程锁缺失

PiPER 适配目录目前没有进程锁。增加锁会改变会话启动和错误处理语义，因此本轮不添加。

解决方案是在确认锁文件位置、生命周期和多进程行为后单独实现，并补对应测试。

### 3. Ctrl+C 到硬件 stop 的映射未确认

当前退出路径会关闭会话和 ROS 节点，但没有已核实的 PiPER 驱动 stop 或禁能接口。

解决方案是先取得 PiPER 官方 stop 接口依据。没有依据时不能把停止发布新目标写成硬件急停等价物。

### 4. 低速上限和完整 table_guard 未实现

配置模板现在有 max_bringup_speed_m_s 和 table_z_m 字段，但它们是占位字段。当前实现没有因为这些字段而新增速度夹紧或中间路径检查。

解决方案需要先确认 PiPER 原生速度控制层、关节轨迹接口和桌面高度标定，再单独实现。当前不会把 null 字段当成可执行限制。

### 5. 状态读取没有统一的“控制器空闲”映射

运动命令路径已经保留所有关节速度小于 0.01 rad/s 的既有判断和 200 ms 的反馈新鲜度基准。普通 state() 与 wait() 还没有新增控制器空闲门槛。

解决方案是先核实 PiPER 的控制器空闲状态到底对应哪个反馈字段。没有可靠映射前，不把 motion_status 或其他字段推断成 Franka 的 controlling 状态。本轮不增加推断规则。

### 6. 配置仍是可迁移模板，不是实机标定结果

相机序列号、分辨率、内参、双臂基座变换、两只腕相机独立外参、TCP、桌高、工作区和速度仍为占位或依赖现有数据目录。配置文件已具备字段位置，但没有真实硬件值。

解决方案是完成 Stage A 只读标定复核后填写这些字段，并保存 to_pixel 投影图和 to_world 回投结果。本轮不填写未经核实的值。

### 7. Stage B、Stage C、Stage D 的独立验收脚本仍缺失

目前没有 PiPER 专用的 ±3 cm smoke test、固定的 SAM3 find/measure 验收脚本，也没有把 4B/9B、SPEC_METHOD=none、单 GPU 的完整任务命令固化成 PiPER 脚本。

解决方案是等 Stage A 硬件标定确认后，再按阶段分别增加入口。本轮不因为脚本缺失而隐式开启运动。

## 验证结果

- python3 -m py_compile 通过，覆盖 evaluation.py、client.py 和 server.py
- bash -n examples/eval/eval_piper.sh 通过
- piper.example.json JSON 校验通过
- 最小对齐测试 7 passed
- 现有 PiPER 命令、规划和帮助测试 74 passed, 33 skipped
- test_native_calls_through_stock_driver 因当前环境缺少 rclpy 未能运行，这不是本轮代码失败

## 结论

本轮已经完成上游文档中不依赖真实硬件事实的最小文件和入口对齐，并保留现有 PiPER 的 0.01 rad/s、200 ms、arc 和反馈逻辑。适配仍不能称为完全对齐，因为控制器级保护、控制器空闲映射、真实标定数据和分阶段硬件验收尚未完成。它们需要明确的 PiPER 硬件依据和单独授权，当前没有自行新增。

## 证据文件

- 约束文件 /home/ccc/fast_rua_piper/AGENT.md
- 上游适配文档 /home/ccc/fast_rua_piper/Fast-RUA/docs/real_robot_adaptation.md
- PiPER 适配目录 /home/ccc/fast_rua_piper/Fast-RUA/harness/src/rua_harness/real/piper/
- 配置模板 /home/ccc/fast_rua_piper/Fast-RUA/harness/config/piper.example.json
- 评估脚本 /home/ccc/fast_rua_piper/Fast-RUA/examples/eval/eval_piper.sh
