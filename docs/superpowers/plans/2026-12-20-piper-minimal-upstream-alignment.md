# PiPER 最小上游对齐实施计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 只补 Fast-RUA 上游适配文档明确要求、且不新增硬件检查或保护语义的 PiPER 适配表面。

**Architecture:** 保留现有 PiPER 运动和反馈逻辑不变，只补文件契约、显式只读/允许运动入口、默认只读检查脚本、配置模板字段和缺失的提示词文件。硬件 stop、速度 cap、flock、table guard 和控制器 idle 映射留待有明确硬件依据后处理。

**Tech Stack:** Python 3.11 harness、ROS 2 Humble、Bash、JSON、pytest。

**Spec:** /home/ccc/fast_rua_piper/AGENT.md and upstream docs/real_robot_adaptation.md

## Global Constraints

- 不修改 runtime/、kernel/、vision/、benches/ 或 real/franka/。
- 不新增未被用户明确授权的检查、保护、阈值或硬件语义。
- 保留现有 0.01 rad/s、200 ms、arc 分段逻辑和现有测试期望。
- 没有真实硬件依据的配置字段使用 null 或说明性占位，不伪造 PiPER 参数。

---

### Task 1: 只读入口与 CLI 兼容

**Files:**
- Modify: /home/ccc/fast_rua_piper/Fast-RUA/harness/src/rua_harness/real/piper/evaluation.py
- Modify: /home/ccc/fast_rua_piper/Fast-RUA/harness/src/rua_harness/real/piper/client.py
- Modify: /home/ccc/fast_rua_piper/Fast-RUA/harness/src/rua_harness/real/piper/server.py
- Test: /home/ccc/fast_rua_piper/Fast-RUA/harness/tests/piper/test_cli.py

**Interfaces:**
- Add --allow-motion as an explicit opt-in flag.
- Default remains read-only.
- Existing ALLOW_MOTION=1 remains necessary for actual writes.

- [x] Write a failing parser test for --allow-motion and default read-only behavior.
- [x] Run the targeted test and verify it fails because the flag is absent.
- [x] Add the smallest argument propagation from evaluation.py to client.py/server.py.
- [x] Run the targeted test and the existing CLI tests.

### Task 2: eval_piper.sh default check

**Files:**
- Modify: /home/ccc/fast_rua_piper/Fast-RUA/examples/eval/eval_piper.sh
- Test: /home/ccc/fast_rua_piper/Fast-RUA/harness/tests/piper/test_cli.py

**Interfaces:**
- ALLOW_MOTION other than 1 runs read-only --check by default.
- ALLOW_MOTION=1 does not inject a task or hardware command by itself.
- Explicit caller arguments remain supported.

- [x] Write a failing shell behavior test using demo mode.
- [x] Run it and verify current no-argument behavior does not satisfy it.
- [x] Add the minimal shell branch.
- [x] Run bash syntax and the targeted test.

### Task 3: Config and prompt file contract

**Files:**
- Modify: /home/ccc/fast_rua_piper/Fast-RUA/harness/config/piper.example.json
- Create: /home/ccc/fast_rua_piper/Fast-RUA/harness/prompts/piper/01-world.robolab.md
- Create: /home/ccc/fast_rua_piper/Fast-RUA/harness/prompts/piper/02-seeing.robolab.md
- Test: /home/ccc/fast_rua_piper/Fast-RUA/harness/tests/piper/test_prompt.py

**Interfaces:**
- Add only declarative fields required by the adaptation document, with null or explicit placeholders where hardware data is unavailable.
- Keep the existing system_prompt.md runtime prompt unchanged in this task.

- [x] Write a failing file-contract test for both prompt files and required config keys.
- [x] Run it and verify the files or keys are missing.
- [x] Copy the two upstream reference prompt files and add only PiPER hardware notes where needed.
- [x] Add declarative config keys without changing validation behavior.
- [x] Run the targeted prompt/config tests.

### Task 4: Verification and report update

**Files:**
- Modify: /home/ccc/fast_rua_piper/Fast-RUA/docs/piper/2026-12-20-real-robot-adaptation-audit.md

- [x] Run JSON validation, Bash syntax, and the focused PiPER tests with the available Python environment.
- [x] Record remaining hardware-dependent gaps without implementing them.
- [ ] Confirm protected directories remain source-identical to the local upstream snapshot. No local upstream snapshot is available in this workspace, so this remains an explicit limitation.

---
