**PiPER 双臂 × Fast-RUA 真机联调记录 · 右臂将香蕉放入盘子**

2026 年 12 月 19 日，北京时间。本次只观察、测量并预览运动。模型连接现有 piper_ros、三路 RGB-D 与 SAM3。三个会话均设置 `ALLOW_MOTION=0`，共记录 123 次 `goto`，其中 120 次为 `dry_run=True` 预览。第三轮有 3 次遗漏预览参数，均在发布之前被拒绝。没有调用夹爪、回程或使能，没有执行实物抓取。

**优先处理模型的动作选择与结束行为。** 三轮都能识别目标并返回可达性结果，但都用完八轮回复，没有主动调用 finish。第三轮第 4、6、8 个 Python 单元省略了预览参数。每次都在第一条左臂调用上收到 `NotExecuted`，同一单元中的右臂指令和拍照没有继续执行。该轮还将右臂绝对 Z 设为 259 mm，比实测 219 mm 高约 40 mm，与要求的 20 mm 不符。该问题在实机执行前需要解决。

**现场与结果**

两臂分别从反馈位置上移 20 mm 的终点逆解通过。右臂使用 45° 俯仰、0° 偏航、0° 滚转时，香蕉和盘子上方各两个高度在第二轮均得到逆解。该姿态由我在第二轮指令中指定。所有预览均以各自调用时的关节反馈为起点，不构成连续轨迹。

首轮左臂 TCP 约为（185.64，0.00，238.78）mm，右臂约为（176.08，−608.73，219.02）mm。开度反馈分别为 99.8 mm 和 99.5 mm。左基座为原点，X 向前、Y 向左、Z 向上，桌面配置为 0 mm。主相机拍到完整目标，第一轮腕部画面只显示局部。

![第一轮主相机分割与回投](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/banana-plate-20261219-hijBjL/model01-midsection.png)

白色十字表示包围盒中心投影，紫色叉表示同一图像行的果身内部采样点，蓝圈为整张香蕉掩码中离边界最远的像素。图中两种彩色标记用于检查几何，均未作为真实运动指令。

**运行轨迹**

| 会话 | 起止时间 | 回复数 | goto 次数 / 不同参数 | 可达 / 无解 / 拒绝 | 结束原因 |
|---|---|---:|---:|---:|---|
| 1 | 13:02:22 – 13:03:23 | 8 | 71 / 45 | 48 / 23 / 0 | turn_limit |
| 2 | 13:04:01 – 13:05:03 | 8 | 40 / 14 | 8 / 32 / 0 | turn_limit |
| 3 | 13:05:32 – 13:06:13 | 8 | 12 / 6 | 9 / 0 / 3 | turn_limit |

同一目标重复预览按实际调用次数计数。不同参数按日志中的参数字符串计数。无解表示在当前起始状态和姿态下，求解器没有返回满足约束的终点。

第一轮模型自主选择姿态。它正确测量两个目标并预览双臂上移，随后反复调整姿态。第二轮要求只做六次预览，模型把部分左臂目标换成了香蕉和盘子附近的绝对点，重复搜索左臂位置。前两轮均耗尽八轮回复，未调用 finish。第三轮用英文缩短为上移和上方预览，仍未按任务结束。三轮均未改动项目源码和驱动。下表与逐条记录保留实际调用，完成状态以原始结果为准。

**视觉测量**

| 会话 | 目标 | 世界中心 XYZ，mm | 长宽高，mm | SAM3 分数 | 有效深度点 / 掩码像素 |
|---|---|---|---|---:|---:|
| 1 | banana | （398.2，-494.0，20.1） | （165.2，63.2，23.1） | 0.965 | 2832 / 3230 |
| 1 | plate | （424.9，-226.4，9.6） | （156.4，151.9，13.5） | 0.926 | 9637 / 10091 |
| 2 | banana | （399.4，-494.4，20.2） | （168.9，63.3，21.9） | 0.961 | 2814 / 3210 |
| 2 | plate | （425.4，-226.8，9.4） | （156.5，152.2，14.1） | 0.883 | 9645 / 10101 |
| 3 | banana | （398.6，-494.0，20.4） | （167.1，63.3，21.2） | 0.961 | 2804 / 3198 |
| 3 | plate | （423.8，-226.9，9.6） | （156.8，151.6，11.7） | 0.902 | 9643 / 10099 |

前两轮 banana 的三维中心距离为 1.27 mm。这反映同一静止场景下的重复性，绝对位置误差还需外部基准测量。

前两轮 plate 的三维中心距离为 0.67 mm。这反映同一静止场景下的重复性，绝对位置误差还需外部基准测量。

**抓取点复核**

model01 的拟合中心到香蕉掩码边缘约 1.0 px。同一图像行选取距边缘较远的像素 [484, 237]，到边缘约 13.2 px。对周围半径 5 px 内的 45 个表面点取坐标中位数，得到 （388.7，-507.8，31.5） mm。与拟合中心的水平距离为 16.8 mm。

model02 的拟合中心到香蕉掩码边缘约 1.0 px。同一图像行选取距边缘较远的像素 [484, 236]，到边缘约 13.2 px。对周围半径 5 px 内的 45 个表面点取坐标中位数，得到 （390.9，-508.6，30.9） mm。与拟合中心的水平距离为 16.6 mm。

果身弯曲导致包围盒中心靠近内侧边界。表面采样的 Z 代表相机看见的外表面，不能直接当作夹爪闭合高度。香蕉长约 165–169 mm，盘子外轮廓长约 156–157 mm，目标能否完全落在盘内还取决于盘沿和香蕉弯曲形状。

**模型实际预览的关键目标**

| 会话 | goto 实际参数 | 结果 |
|---|---|---|
| 1 | `'left', None, by=(0, 0, 0.02), path='auto', dry_run=True, contact=False, gentle=False` | 可达 |
| 1 | `'right', None, by=(0, 0, 0.02), path='auto', dry_run=True, contact=False, gentle=False` | 可达 |
| 2 | `'right', (0.399, -0.494, 0.025), pitch=45, yaw=0, roll=0, path='auto', dry_run=True, contact=False, gentle=False` | 可达 |
| 2 | `'right', (0.425, -0.227, 0.045), pitch=45, yaw=0, roll=0, path='auto', dry_run=True, contact=False, gentle=False` | 可达 |
| 2 | `'right', (0.399, -0.494, 0.14), pitch=45, yaw=0, roll=0, path='auto', dry_run=True, contact=False, gentle=False` | 可达 |
| 2 | `'right', (0.425, -0.227, 0.14), pitch=45, yaw=0, roll=0, path='auto', dry_run=True, contact=False, gentle=False` | 可达 |

**预览点复核**

我用同一版标定与保存的关节反馈离线调用项目原有逆运动学，右臂物体点固定姿态为（45，0，0）°，上移点保持原姿态。下表取第二轮录制帧。

| 目标 | TCP 世界 XYZ，mm | 终点逆解 |
|---|---|---|
| 左臂上移 | （185.6，-0.0，258.8） | 通过 |
| 右臂上移 | （176.1，-608.7，239.0） | 通过 |
| 香蕉上方和抬升复用点 | （399.4，-494.4，140.0） | 通过 |
| 香蕉拟合中心附近 | （399.4，-494.4，25.0） | 通过 |
| 盘子上方 | （425.4，-226.8，140.0） | 通过 |
| 盘子释放候选 | （425.4，-226.8，45.0） | 通过 |
| 果身中段上方 | （390.9，-508.6，140.0） | 通过 |
| 果身中段附近 | （390.9，-508.6，25.0） | 通过 |

用原厂 URDF 夹爪可视网格估算，右臂姿态（45，0，0）°、TCP 高度 25 mm 时，几何开度 0.0 mm 的最低点 Z 为 14.4 mm，几何开度 70.0 mm 的最低点 Z 为 14.4 mm。URDF 几何开度与 ROS 下发的 0.1 m 全开目标分别记录。仅计算该终点下的夹爪模型，不包含桌面起伏、整臂、实物差异和途经轨迹。

后续优先解决两项问题。先核对模型能否按指定臂、相对位移和次数结束任务，再用局部果身与盘内边界选取夹持、放置位置。

**每轮执行明细**

**第 1 轮**　模型 fast-rua-4b-sft，帧 1797656543.142707109，三机时间跨度 19.3 ms，耗时 60.8 s，标定复核 True。

模型没有提交 finish。失败单元 []。

[完整提示和任务卡](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-umht1tj9/piper_sx_lx-20261219T130222/prompt.md) · [代码与回显](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-umht1tj9/piper_sx_lx-20261219T130222/cells.jsonl) · [事件与耗时](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-umht1tj9/piper_sx_lx-20261219T130222/events.jsonl) · [对话](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-umht1tj9/piper_sx_lx-20261219T130222/transcript.json) · [模型结果](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-umht1tj9/piper_sx_lx-20261219T130222/result.json)

[运行报告](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-umht1tj9/report.json) · [同步 RGB-D](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-umht1tj9/frame.rua) · [标定与反馈](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-umht1tj9/frame.json) · [主视角](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-umht1tj9/head.png) · [左腕](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-umht1tj9/left_wrist.png) · [右腕](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-umht1tj9/right_wrist.png) · [全部终点预览](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/banana-plate-20261219-hijBjL/model01-ik.csv)

| 回复 | 实际代码 | 调用 | 可达 / 无解 / 拒绝 | 单元耗时，秒 |
|---|---|---|---:|---:|
| 1 | [单元 1](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-umht1tj9/piper_sx_lx-20261219T130222/cells/001.py) | task × 1, measure × 2, look × 1 | 0 / 0 / 0 | 1.14 |
| 2 | [单元 2](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-umht1tj9/piper_sx_lx-20261219T130222/cells/002.py) | state × 1, goto × 5 | 3 / 2 / 0 | 0.1 |
| 3 | [单元 3](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-umht1tj9/piper_sx_lx-20261219T130222/cells/003.py) | goto × 8 | 6 / 2 / 0 | 0.17 |
| 4 | [单元 4](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-umht1tj9/piper_sx_lx-20261219T130222/cells/004.py) | goto × 10 | 7 / 3 / 0 | 0.21 |
| 5 | [单元 5](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-umht1tj9/piper_sx_lx-20261219T130222/cells/005.py) | goto × 9 | 6 / 3 / 0 | 0.2 |
| 6 | [单元 6](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-umht1tj9/piper_sx_lx-20261219T130222/cells/006.py) | goto × 13 | 9 / 4 / 0 | 0.3 |
| 7 | [单元 7](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-umht1tj9/piper_sx_lx-20261219T130222/cells/007.py) | goto × 13 | 10 / 3 / 0 | 0.28 |
| 8 | [单元 8](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-umht1tj9/piper_sx_lx-20261219T130222/cells/008.py) | goto × 13 | 7 / 6 / 0 | 0.28 |

**第 2 轮**　模型 fast-rua-4b-sft，帧 1797656641.879409552，三机时间跨度 20.6 ms，耗时 61.4 s，标定复核 True。

模型没有提交 finish。失败单元 []。

[完整提示和任务卡](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-yxzcg989/piper_sx_lx-20261219T130401/prompt.md) · [代码与回显](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-yxzcg989/piper_sx_lx-20261219T130401/cells.jsonl) · [事件与耗时](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-yxzcg989/piper_sx_lx-20261219T130401/events.jsonl) · [对话](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-yxzcg989/piper_sx_lx-20261219T130401/transcript.json) · [模型结果](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-yxzcg989/piper_sx_lx-20261219T130401/result.json)

[运行报告](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-yxzcg989/report.json) · [同步 RGB-D](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-yxzcg989/frame.rua) · [标定与反馈](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-yxzcg989/frame.json) · [主视角](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-yxzcg989/head.png) · [左腕](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-yxzcg989/left_wrist.png) · [右腕](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-yxzcg989/right_wrist.png) · [全部终点预览](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/banana-plate-20261219-hijBjL/model02-ik.csv)

| 回复 | 实际代码 | 调用 | 可达 / 无解 / 拒绝 | 单元耗时，秒 |
|---|---|---|---:|---:|
| 1 | [单元 1](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-yxzcg989/piper_sx_lx-20261219T130401/cells/001.py) | task × 1, state × 1, measure × 2, look × 1 | 0 / 0 / 0 | 0.29 |
| 2 | [单元 2](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-yxzcg989/piper_sx_lx-20261219T130401/cells/002.py) | goto × 6 | 5 / 1 / 0 | 0.14 |
| 3 | [单元 3](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-yxzcg989/piper_sx_lx-20261219T130401/cells/003.py) | goto × 4 | 3 / 1 / 0 | 0.09 |
| 4 | [单元 4](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-yxzcg989/piper_sx_lx-20261219T130401/cells/004.py) | goto × 6 | 0 / 6 / 0 | 0.14 |
| 5 | [单元 5](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-yxzcg989/piper_sx_lx-20261219T130401/cells/005.py) | goto × 6 | 0 / 6 / 0 | 0.15 |
| 6 | [单元 6](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-yxzcg989/piper_sx_lx-20261219T130401/cells/006.py) | goto × 6 | 0 / 6 / 0 | 0.14 |
| 7 | [单元 7](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-yxzcg989/piper_sx_lx-20261219T130401/cells/007.py) | goto × 6 | 0 / 6 / 0 | 0.15 |
| 8 | [单元 8](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-yxzcg989/piper_sx_lx-20261219T130401/cells/008.py) | goto × 6 | 0 / 6 / 0 | 0.14 |

**第 3 轮**　模型 fast-rua-4b-sft，帧 1797656733.010748148，三机时间跨度 19.4 ms，耗时 40.6 s，标定复核 True。

模型没有提交 finish。失败单元 [4, 6, 8]。

单元 4 的错误回显

```text
Traceback (cell lines):
  line 1:  print(robot.goto('left', (0.186,0.0,0.259), pitch=-6,yaw=0,roll=0))
NotExecuted: preview only, execution requires ALLOW_MOTION=1
```

单元 6 的错误回显

```text
Traceback (cell lines):
  line 1:  print(robot.goto('left', (0.186,0.0,0.259), pitch=-6,yaw=0,roll=0))
NotExecuted: preview only, execution requires ALLOW_MOTION=1
```

单元 8 的错误回显

```text
Traceback (cell lines):
  line 1:  print(robot.goto('left', (0.186,0.0,0.259), pitch=-6,yaw=0,roll=0))
NotExecuted: preview only, execution requires ALLOW_MOTION=1
```

[完整提示和任务卡](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-gvkgvod3/piper_sx_lx-20261219T130532/prompt.md) · [代码与回显](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-gvkgvod3/piper_sx_lx-20261219T130532/cells.jsonl) · [事件与耗时](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-gvkgvod3/piper_sx_lx-20261219T130532/events.jsonl) · [对话](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-gvkgvod3/piper_sx_lx-20261219T130532/transcript.json) · [模型结果](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-gvkgvod3/piper_sx_lx-20261219T130532/result.json)

[运行报告](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-gvkgvod3/report.json) · [同步 RGB-D](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-gvkgvod3/frame.rua) · [标定与反馈](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-gvkgvod3/frame.json) · [主视角](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-gvkgvod3/head.png) · [左腕](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-gvkgvod3/left_wrist.png) · [右腕](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-gvkgvod3/right_wrist.png) · [全部终点预览](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/banana-plate-20261219-hijBjL/model03-ik.csv)

| 回复 | 实际代码 | 调用 | 可达 / 无解 / 拒绝 | 单元耗时，秒 |
|---|---|---|---:|---:|
| 1 | [单元 1](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-gvkgvod3/piper_sx_lx-20261219T130532/cells/001.py) | state × 1, measure × 2, look × 1 | 0 / 0 / 0 | 0.87 |
| 2 | [单元 2](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-gvkgvod3/piper_sx_lx-20261219T130532/cells/002.py) | goto × 3 | 3 / 0 / 0 | 0.07 |
| 3 | [单元 3](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-gvkgvod3/piper_sx_lx-20261219T130532/cells/003.py) | goto × 2 | 2 / 0 / 0 | 0.02 |
| 4 | [单元 4](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-gvkgvod3/piper_sx_lx-20261219T130532/cells/004.py) | goto × 1 | 0 / 0 / 1 | 0.01 |
| 5 | [单元 5](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-gvkgvod3/piper_sx_lx-20261219T130532/cells/005.py) | goto × 2 | 2 / 0 / 0 | 0.02 |
| 6 | [单元 6](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-gvkgvod3/piper_sx_lx-20261219T130532/cells/006.py) | goto × 1 | 0 / 0 / 1 | 0.01 |
| 7 | [单元 7](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-gvkgvod3/piper_sx_lx-20261219T130532/cells/007.py) | goto × 2 | 2 / 0 / 0 | 0.02 |
| 8 | [单元 8](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-gvkgvod3/piper_sx_lx-20261219T130532/cells/008.py) | goto × 1 | 0 / 0 / 1 | 0.01 |

**第三轮的执行记录**

第 4、6、8 个单元在左臂请求被拒后，日志中均未出现右臂动作。依次查看 [单元 4](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-gvkgvod3/piper_sx_lx-20261219T130532/cells/004.py) · [单元 6](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-gvkgvod3/piper_sx_lx-20261219T130532/cells/006.py) · [单元 8](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-gvkgvod3/piper_sx_lx-20261219T130532/cells/008.py) 以及 [第三轮预览与拒绝明细](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/banana-plate-20261219-hijBjL/model03-ik.csv)。

**复查入口**

启动选项为 `ALLOW_MOTION=0` 配合 `--robot --with-cameras --sam3 --task`，执行脚本为 [eval_piper.sh](/home/ccc/fast_rua_piper/Fast-RUA/examples/eval/eval_piper.sh)。模型与 SAM3 通过项目现有服务连接。原始任务及预检见 [preflight.log](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/banana-plate-20261219-hijBjL/preflight.log) · [instruction.txt](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/banana-plate-20261219-hijBjL/instruction.txt) · [instruction02.txt](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/banana-plate-20261219-hijBjL/instruction02.txt) · [instruction03.txt](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/banana-plate-20261219-hijBjL/instruction03.txt)。

复核使用归档帧重跑 SAM3，并将测量中心按同一帧相机参数回投。逐次逆解和复核结果可查 [midsection.json](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/banana-plate-20261219-hijBjL/midsection.json) · [offline-ik.json](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/banana-plate-20261219-hijBjL/offline-ik.json) · [check_projection.py](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/banana-plate-20261219-hijBjL/check_projection.py) · [midsection.py](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/banana-plate-20261219-hijBjL/midsection.py) · [offline-ik.py](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/banana-plate-20261219-hijBjL/offline-ik.py) · [summarize_calls.py](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/banana-plate-20261219-hijBjL/summarize_calls.py) · [nominal-heights.py](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/banana-plate-20261219-hijBjL/nominal-heights.py)。
