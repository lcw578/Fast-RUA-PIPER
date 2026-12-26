# PiPER 项目目录

[Fast-RUA 的 PiPER 代码](/home/ccc/fast_rua_piper/Fast-RUA/harness/src/rua_harness/real/piper) 包含会话、状态转换、标定、运动学和观测。系统 Python 3.10 处理 ROS 2 Humble 消息和运动学，Python 3.11 运行 Fast-RUA。两者通过本地套接字交换观测、原生调用及其结果。使用方法见[双臂控制与观测](/home/ccc/fast_rua_piper/Fast-RUA/docs/piper/OBSERVER.md)。

[原厂 ROS 工作区](/home/ccc/piper_ros) 负责驱动、CAN 和硬件控制。[接口设计](/home/ccc/fast_rua_piper/docs/superpowers/specs/2026-12-18-piper-ros-design.md) 描述如何复用现有话题接入五个原生方法。

[本机数据目录](/home/ccc/fast_rua_piper/fast_rua_piper_data) 下的 `calibration/archive` 保存联合标定及校验清单，`runs` 保存实测数据和观测结果，`screenshots` 保存截图，`envs` 保存运行环境。历史采集路径由标定文件直接引用。
