**PiPER 香蕉入盘联调复盘 · 夹爪反馈与首次抬升**

2026 年 12 月 19 日。使用抓取会话的原始消息和图像做模型回放，并用内存反馈测试命令。没有接入 ROS 控制或执行模型生成的动作。

**第 5 轮已收到夹持反馈。** 模型调用右夹爪闭合、状态查询和主视角观察，得到目标 0、反馈开度 30.3 mm、holding inferred。反馈及图片都在第 6 轮的输入历史中。左臂当时的目标和 holding 为 unknown。

第 6 轮没有生成独立抬升，模型改动了 XY 和高度，直接瞄准盘子上方（425，−227，120）mm，俯仰 60°。第 6、7 轮都在同一个 Python 单元内连续写了预览和实动，未根据预览结果分支，两条实动请求均因逆解失败而未发布。第 6 至 8 轮盘子目标的 14 次显式预览都未找到解，尝试的俯仰角均不低于 60°。最后达到 8 轮上限。

前段也有一处需记录的观察问题。第 4 轮右腕画面裁边，重新测量返回 NOT FOUND，模型使用了首次测量的 XY。这与闭合后的状态推断相互独立。

[实际代码及输出](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-zsl54oz9/piper_sx_lx-20261219T133000/cells.jsonl) · [模型对话](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-zsl54oz9/piper_sx_lx-20261219T133000/transcript.json) · [发布前检查和到位反馈](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/banana-plate-live-20261219-tou8g9/commands.jsonl) · [新会话检查](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/banana-plate-live-20261219-tou8g9/after.json)

**为什么新会话出现 unknown**

ROS 的 /joint_right 在 JointState 的 gripper 位置项提供开度，/joint_states_ctrl_right 提供控制消息回读。驱动也填充 effort，本项目读取位置与开度来推断接触。状态中的 goal 使用 0 表示全闭，1 表示全开，width_m 是以米计的反馈。

PiPER 的目标和稳定间距保存在每个 Commands 实例的 local_targets 内。闭合过程中，命令请求为 0、开度缩小至少 2 mm、剩余间距大于 1 mm 且稳定至少 0.1 秒，结合到位反馈可推断接触。单凭间距不能确定夹住的是哪件物体。闭合时未进行离桌验证。

新会话第一次读取到 30.1 mm，但 control=None、control_received=0.0，进程中没有有效的目标记录。旧进程的稳定间距也已丢失。日志无法确定当时是没有收到控制消息，还是回调丢弃了无效消息。无目标时，首次 goto 省略 grip 会以实测间距初始化。仅补回目标 0 时，目标可见，holding 仍缺少稳定间距依据。

[目标与反馈处理](/home/ccc/fast_rua_piper/Fast-RUA/harness/src/rua_harness/real/piper/commands.py:91) · [闭合与到位](/home/ccc/fast_rua_piper/Fast-RUA/harness/src/rua_harness/real/piper/commands.py:234) · [目标回读](/home/ccc/fast_rua_piper/Fast-RUA/harness/src/rua_harness/real/piper/ros.py:136) · [原厂双臂话题](/home/ccc/piper_ros/src/piper/launch/start_two_piper.launch.py:94) · [原厂开度与目标](/home/ccc/piper_ros/src/piper/piper/piper_ctrl_single_node.py:179)

**Franka RoboLab 的做法**

Robotiq 的 position 和 requested_position 分别给出当前位置与请求位置。RoboLab 把寄存器位置换算为标称指间距，把请求位置换算成目标开度。新建会话时，目标开度比例不超过 0.02 且估算间距大于 4 mm，就初始化为推断夹持。运行中根据间距变化检查滑脱。底层还有 object_state 等状态供动作完成判断使用。4 mm 属于参考实现。

Franka 的提示要求读闭合后实际 TCP、同 XY 保持姿态和夹持先抬升，确认成功后再转移，到达后独立松爪。PiPER 的提示已有分段要求，但没有同样明确地禁止第一步同时改变 XY 和 Z。PiPER 的关节目标控制只能约束终点。

[寄存器读数](/home/ccc/fast_rua_piper/Fast-RUA/harness/src/rua_harness/real/franka/robolab.py:63) · [启动推断](/home/ccc/fast_rua_piper/Fast-RUA/harness/src/rua_harness/real/franka/robolab.py:352) · [间距阈值](/home/ccc/fast_rua_piper/Fast-RUA/harness/src/rua_harness/benches/armhost.py:35) · [状态确认](/home/ccc/fast_rua_piper/Fast-RUA/harness/src/rua_harness/real/franka/controller.py:268) · [当时参考的 Franka 动作顺序](/home/ccc/fast_rua_piper/Fast-RUA/harness/prompts/franka/01-world.robolab.md:146) · [该轮 PiPER 提示](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/robot-zsl54oz9/piper_sx_lx-20261219T133000/prompt.md)

**只回放第 6 轮的模型选择**

用同一 fast-rua-4b-sft 服务，保留原系统提示、前五轮已发生的工具结果、六张图和权限文字。只在首条任务文本后添加不同说明，每种生成一次，temperature=0。回放脚本没有执行模型代码。原指令组的输入为 5902 tokens，与当次第 6 轮记录相符，生成的代码逐字复现。

| 追加内容 | 第一个动作 |
|---|---|
| [原任务](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/banana-plate-live-20261219-tou8g9/after-close-review-LTbkpZ/baseline.json) | 预览盘子上方，随后无条件请求同一姿态 |
| [明确先抬升再转移](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/banana-plate-live-20261219-tou8g9/after-close-review-LTbkpZ/separate.json) | 当前 XY 抬到 150 mm |
| [指定先上抬 100 mm 并检查](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/banana-plate-live-20261219-tou8g9/after-close-review-LTbkpZ/relative.json) | 相对上移 100 mm，随后看图、查状态 |
| [再给角度和参数示例](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/banana-plate-live-20261219-tou8g9/after-close-review-LTbkpZ/specific.json) | 相对上移 100 mm，随后看图、查状态 |

建议先使用已测试的 relative 组，保留系统提示和前半段的抓取逻辑。该方案只验证了给定前五轮历史后的下一次决策，无法保证从第一轮重新运行时后续结果一致。

> Pick up the banana with your right arm and place it on the plate. After closing, first lift the right arm by 0.10 m at the current XY, preserving grip and orientation. Check the result and look at the banana before moving toward the plate. For any preview, execute only if it reached its target.

**内存测试**

使用现场抓取结束姿态和项目自身的 Commands、标定与逆解器，模拟关节精确跟踪和闭合后 30.3 mm 稳定间距。保持同一会话，抬升目标增加 100 mm 后高度为 123.1 mm。尝试在该点先调姿，30° 未解，35° 有解。在 35° 下，调姿、等高转移到盘子 XY、降低目标到 65 mm、单独打开的测试通过。闭合至下降的五次目标都为 0，打开时为 0.1 m。旧报告中从 150 mm 直接改变姿态并移至盘子上方的试验与这里的原地调姿是不同目标。

模拟只覆盖接口和终点逆解，未模拟接触力、物体运动、实际关节轨迹、碰撞或放置效果。模型未执行这段人工指定的模拟路径。

[模型回放脚本](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/banana-plate-live-20261219-tou8g9/after-close-review-LTbkpZ/replay.py) · [内存验证脚本](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/banana-plate-live-20261219-tou8g9/after-close-review-LTbkpZ/memory_check.py) · [模拟及会话重建结果](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/banana-plate-live-20261219-tou8g9/after-close-review-LTbkpZ/memory.json) · [命令层测试结果](/home/ccc/fast_rua_piper/fast_rua_piper_data/runs/banana-plate-live-20261219-tou8g9/after-close-review-LTbkpZ/commands-tests.txt)
