**PiPER 真机联调记录 · 右臂香蕉入盘的单句指令测试**

模型自主测量了香蕉和盘子，所有运动预览都选对了右臂。第 4 轮已找到覆盖前三个目标的 45° 俯仰角。第 5 至 8 轮原样重复搜索，没有提交 finish。会话达到 8 轮上限，实际抓取与放置尚未执行。

> Pick up the banana with your right arm and place it on the plate.

北京时间 2026-12-19 13:16:01 至 13:16:56，启动到退出共 55.9 秒，模型会话 55.4 秒。使用 fast-rua-4b-sft、真实 ROS 关节反馈、三路 RGB-D 和 SAM3。运行参数为 `ALLOW_MOTION=0` 和 `--robot --with-cameras --sam3 --task`。本次系统消息与前三次逐字相同。任务卡给出这句指令及当前权限，允许预览并禁用夹爪与回程。

**模型的操作**

首轮读取 `robot.task`，先后调用 `measure` 测量香蕉和盘子，再调用 `state()`。模型收到三张起始相机图，没有再调用 `look()`。两个测量均使用头部 RGB-D。香蕉夹持偏航建议为 −12°，模型沿用这一角度，将香蕉中心取整到毫米作为抓取候选点。

| 物体 | 世界中心 XYZ，mm | 尺寸，mm | 有效深度点 / 掩码像素 | SAM3 分数 |
|---|---|---|---:|---:|
| 香蕉 | （399.6，-494.4，19.9） | （168.3，63.0，21.9） | 2805 / 3199 | 0.961 |
| 盘子 | （424.6，-227.1，9.4） | （155.4，153.3，13.6） | 9649 / 10104 | 0.887 |

| 回复 | 模型行为 | 预览数 | 新参数组合 | 有解 | 未找到解 |
|---:|---|---:|---:|---:|---:|
| 1 | 读取任务、测量和关节状态 | 0 | 0 | 0 | 0 |
| 2 | 以 90° 预览三个目标 | 3 | 3 | 1 | 2 |
| 3 | 尝试 60°、75°、90° | 6 | 4 | 2 | 4 |
| 4 | 四个目标各尝试七种俯仰角 | 28 | 21 | 13 | 15 |
| 5 | 重复第 4 轮代码和结果 | 28 | 0 | 13 | 15 |
| 6 | 重复第 4 轮代码和结果 | 28 | 0 | 13 | 15 |
| 7 | 重复第 4 轮代码和结果 | 28 | 0 | 13 | 15 |
| 8 | 重复第 4 轮代码和结果 | 28 | 0 | 13 | 15 |

149 次 `goto` 均为右臂 `dry_run=True`，共 28 种参数组合，其中 13 种有解。按实际调用次数累计，68 次有解，81 次未找到解。没有请求实际动作，也没有调用夹爪或回程。

**右臂终点逆运动学**

全部预览固定 yaw = −12°、roll = 0°。第 4 轮尝试的 pitch 包括 0°、20°、35°、45°、60°、75° 和 90°。下表按参数去重，目标名称按坐标解释。

| 目标 | TCP 世界坐标 XYZ，mm | 找到逆解的 pitch |
|---|---|---|
| 香蕉上方 | (400, -494, 150) | 20°、35°、45°、60°、75° |
| 香蕉中心候选点 | (400, -494, 20) | 20°、35°、45°、60°、75°、90° |
| 盘子上方 | (425, -227, 65) | 45° |
| 盘面附近 | (425, -227, 10) | 20° |

45° 同时覆盖前 3 点。模型另加的盘面附近点在本轮采样中仅 20° 有解，4 点没有共同的已测俯仰角。模型没有解释是否需要最低点，也没有选择最终释放高度。这里只验证单个终点，连续轨迹、夹持和实际释放效果仍未知。

**结束行为与对照**

8 次模型回复均调用 python。第 4 至 8 轮的代码和输出逐字一致。逐轮比对原始输出与对话中的工具消息，均包含完整回显，每轮扫描的 28 条结果都保留在记录里。第 5 至 8 轮合计 112 次预览没有新增组合。没有 Python 单元报错，程序因 `turn_limit` 标记 `ok=false` 并以状态 1 退出。

此前三次长指令分别调用 71、40、12 次 goto，同样用完 8 轮。单句任务移除了双臂上移和指定姿态等步骤，本次只操作右臂预览，重复搜索仍然出现。两类指令的任务要求也不同，无法单独归因于字数或系统提示词。

本轮任务要求实际放置，而会话只允许预览。下一次可单独测试明确的预览终点，观察模型能否主动结束。建议指令为下句，本次没有运行。

> Preview picking up the banana with your right arm and placing it on the plate. After one reachability check per target, call finish and report the results.

**原始记录**

[原始指令](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/banana-plate-short-20261219-qVnsPs/instruction.txt) · [预检](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/banana-plate-short-20261219-qVnsPs/preflight.log) · [开始](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/banana-plate-short-20261219-qVnsPs/start.txt) · [结束](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/banana-plate-short-20261219-qVnsPs/end.txt) · [会话报告](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/banana-plate-short-20261219-qVnsPs/session.json) · [149 次预览明细](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/banana-plate-short-20261219-qVnsPs/goto.csv)

[实际提示词](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-__sho9ae/piper_sx_lx-20261219T131601/prompt.md) · [Python 及回显](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-__sho9ae/piper_sx_lx-20261219T131601/cells.jsonl) · [运行事件](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-__sho9ae/piper_sx_lx-20261219T131601/events.jsonl) · [完整对话](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-__sho9ae/piper_sx_lx-20261219T131601/transcript.json) · [会话结果](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-__sho9ae/piper_sx_lx-20261219T131601/result.json) · [主相机起始图](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-__sho9ae/piper_sx_lx-20261219T131601/pictures/001_start_head.jpg)

[运行报告](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-__sho9ae/report.json) · [同步 RGB-D 帧](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-__sho9ae/frame.rua) · [帧信息](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-__sho9ae/frame.json) · [左腕图](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-__sho9ae/left_wrist.png) · [右腕图](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-__sho9ae/right_wrist.png) · [前三次联调报告](/home/ccc/fast_rua_piper/Fast-RUA/docs/piper/2026-12-19-banana-plate-preview.md)
