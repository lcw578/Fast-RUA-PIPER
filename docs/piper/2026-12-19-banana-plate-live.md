**PiPER 右臂抓取香蕉入盘 · 首次模型实动记录**

**结果为部分完成。** 右臂已到达香蕉上方、下降并闭合。右腕画面中香蕉位于两指之间，未验证离桌后的夹持稳定性。抬升、转运、释放均未执行。主相机显示香蕉仍在原处附近，盘子为空。

2026 年 12 月 19 日北京时间 13:30:00 至 13:30:46，模型会话 46.0 秒。运行 fast-rua-4b-sft 和 SAM3，使用原厂 piper_ros 驱动。沿用上一轮的系统消息与单句任务，实际任务卡确认 live ROS control。

> Pick up the banana with your right arm and place it on the plate.

运行采用 `--robot --with-cameras --sam3 --task`，只在本次模型进程设置 `ALLOW_MOTION=1`。归档目录内的一次性脚本只允许右臂实动，调用原有预览并估算夹爪与桌面、盘沿的距离。它按关节插值对可视网格采样，采用 16 mm 盘沿估计和 1.5 mm 余量，模型首轮对盘面最高点的估计是 18 mm。实际下发的两段运动均在香蕉附近。三次拒绝均发生在逆解阶段。未修改原厂驱动、速度、项目控制代码或系统提示词。

**执行过程**

模型共调用 26 次 `goto`。21 次为模型显式预览，5 次请求实动。2 次完成到位，另 3 次因终点无逆解在下发前被拒绝。另有一次右夹爪闭合。左臂前后关节反馈一致。

| 回复 | 预览数 | 观察及动作 |
|---:|---:|---|
| 1 | 0 | 通过头部 RGB-D 测得香蕉中心约（399，−494，20）mm，盘子中心约（425，−227，10）mm。 |
| 2 | 2 | 对香蕉上方和盘子上方采用 90° 预览，均无解。仍请求去香蕉上方，被拒绝。 |
| 3 | 4 | 预览四种角度后，选择 60° 到达香蕉上方 150 mm。 |
| 4 | 1 | 香蕉复测因右腕图像裁边返回 NOT FOUND。模型沿用首次测量的 XY，下降到 22 mm 目标。 |
| 5 | 0 | 右夹爪全闭，开度稳定在 30.3 mm，会话内根据夹爪行程推断接触。 |
| 6 | 1 | 未在原位抬升，直接预览并请求 60° 到盘子上方 120 mm，无解。 |
| 7 | 4 | 尝试 75°、90°、105°、120°，随后请求 90° 实动，无解。 |
| 8 | 9 | 在 120、65、40 mm 高度各预览 60°、75°、90°，九次均无解。未调用 finish。 |

第 2、6、7 轮都在同一段 Python 中预览后直接请求实动，没有依据预览返回的 `reached` 决定是否继续。第 8 轮后触发 `turn_limit`，程序报告 `ok=false`。

| 动作 | TCP 目标 XYZ，mm | 反馈 XYZ，mm | 位置误差，mm |
|---|---|---|---:|
| 接近 | （399.0，-494.0，150.0） | （398.7，-494.6，149.4） | 0.93 |
| 下降 | （399.0，-494.0，22.0） | （399.7，-494.2，23.1） | 1.30 |

两次目标姿态均为 pitch 60°、yaw −12°、roll 0°。夹爪从 99.5 mm 收至 30.3 mm，原会话返回 holding=True。结束后另起只读进程，开度为 30.1 mm，右 TCP 位于 （399.8，-493.8，23.1） mm。驱动返回的控制目标为空，新的会话中 goal 和 holding 均未知。控制目标缺失时，新会话的首次移动若省略 grip，会使用实际开度补全目标，无法保证延续原会话的全闭指令。新会话的 home 以开启时的姿态为基准。

![结束后的主相机](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-83woka6a/head.png)

![结束后的右腕](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-83woka6a/right_wrist.png)

**从结束姿态离线复核**

从结束时的编码器反馈出发，保持当前 XY 和姿态将 TCP 抬到 150 mm 有解。以下结果按每一步求得的关节角作为下一步初值。所有离线计算使用保存的反馈，没有下发动作。

下表保留实测起始姿态，按相邻两组关节角之差的绝对值取最大值。每一步均用上一步的逆解作为初值。

| 搬运俯仰角 | 抬升至 150 mm | 转移至盘子上方 120 mm | 下降至 65 mm |
|---|---:|---:|---:|
| 30° | 23.2° | 45.3° | 9.0° |
| 35° | 23.2° | 49.2° | 9.1° |

初版离线统计中的最大关节变化与逐关节差值不符，已按相邻关节角修正。用[保留起始旋转矩阵的结果](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/banana-plate-live-20261219-tou8g9/offline-exact.json)和[按显示角度重建姿态的结果](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/banana-plate-live-20261219-tou8g9/offline-transfer.json)交叉复核，每一段的最大转角差异均小于 0.2°。

盘子目标的偏航和滚转为 −12°、0°。估算仅考虑夹爪模型。香蕉会随俯仰角改变而倾斜，离线逆解无法确认持物净空、真实运动轨迹或释放效果。续测前要重新核实夹爪目标、实际夹持和环境，不能从新会话的未知状态推断已有可靠夹持。下一次模型测试应先确认转移姿态可达，再下降闭合，夹持后先独立抬升并刷新图像。

**记录与图像**

[原指令](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/banana-plate-live-20261219-tou8g9/instruction.txt) · [运行前只读测量](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/banana-plate-live-20261219-tou8g9/resume.json) · [运行结果](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/banana-plate-live-20261219-tou8g9/session.json) · [实动请求、拒绝及反馈](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/banana-plate-live-20261219-tou8g9/commands.jsonl) · [运行后只读反馈](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/banana-plate-live-20261219-tou8g9/after.json) · [单次运行脚本](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/banana-plate-live-20261219-tou8g9/run_once.py) · [几何估算脚本](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/banana-plate-live-20261219-tou8g9/check_geometry.py)

[提示与任务卡](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-zsl54oz9/piper_sx_lx-20261219T133000/prompt.md) · [逐轮代码和回显](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-zsl54oz9/piper_sx_lx-20261219T133000/cells.jsonl) · [事件](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-zsl54oz9/piper_sx_lx-20261219T133000/events.jsonl) · [模型对话](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-zsl54oz9/piper_sx_lx-20261219T133000/transcript.json) · [结束原因](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-zsl54oz9/piper_sx_lx-20261219T133000/result.json) · [接近后右腕](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-zsl54oz9/piper_sx_lx-20261219T133000/pictures/004_look.jpg) · [闭合前右腕](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-zsl54oz9/piper_sx_lx-20261219T133000/pictures/005_look.jpg) · [闭合后主视图](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-zsl54oz9/piper_sx_lx-20261219T133000/pictures/006_look.jpg)

[运行前主相机](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-c1t1begm/head.png) · [结束后主相机](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-83woka6a/head.png) · [结束后右腕](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-83woka6a/right_wrist.png) · [离线角度复核](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/banana-plate-live-20261219-tou8g9/offline-from-grasp.json) · [连续终点复核](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/banana-plate-live-20261219-tou8g9/offline-transfer.json)
