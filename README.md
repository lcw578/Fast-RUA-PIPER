<div align="center">

# <img src="assets/logo.svg" width="32" height="42" align="absmiddle" alt="" /> Fast-RUA: Post-Training a Real-Time Robot-Use Agent

Official repository for **["Fast-RUA: Post-Training a Real-Time Robot-Use Agent"](https://arxiv.org/abs/2612.06021)**.

<a href="https://arxiv.org/abs/2612.06021"><img src="assets/badges/arxiv.svg" height="22" alt="arXiv: 2612.06021" /></a>
<a href="https://roboterax.github.io/Fast-RUA/"><img src="assets/badges/project-page.svg" height="22" alt="Project Page" /></a>
<a href="https://huggingface.co/collections/Haodong082399/fast-rua-6b13c0b0edd1cd05b2ad2935"><img src="assets/badges/huggingface.svg" height="22" alt="Hugging Face" /></a>
<a href="https://www.modelscope.cn/collections/haodong123/Fast-RUA"><img src="assets/badges/modelscope.svg" height="22" alt="ModelScope" /></a>
<a href="https://roboterax.github.io/Fast-RUA/join/?v=12077c0d#group-4"><img src="assets/badges/wechat.svg" height="22" alt="Join Fast-RUA WeChat Group 4" /></a>

</div>

## News

- **[2026-12-13]** We updated **Fast-RUA-SFT-Action-Reasoning** with improved data quality. Available on [Hugging Face](https://huggingface.co/datasets/zhide730/Fast-RUA-SFT-Action-Reasoning) and [ModelScope](https://www.modelscope.cn/datasets/zhide730/Fast-RUA-SFT-Action-Reasoning).
- **[2026-12-11]** We added a [guide for integrating new robot hardware with Fast-RUA](docs/real_robot_adaptation.md), covering single- and dual-arm setups, camera calibration, and a staged workflow for building adapters with coding agents and validating them on your own hardware.

<!--
- **[2026-12-10]** We released **Fast-RUA-SFT-Action-Reasoning**, a new simulation Action SFT dataset with concise reasoning before tool calls, on [Hugging Face](https://huggingface.co/datasets/zhide730/Fast-RUA-SFT-Action-Reasoning) and [ModelScope](https://www.modelscope.cn/datasets/zhide730/Fast-RUA-SFT-Action-Reasoning).
- **[2026-12-09] [Important Notice — Please `git pull`]** We unified `examples/eval/` and `serving/` into one-command **3D `rua_harness`** evaluation scripts with **non-thinking mode** (`enable_thinking=false`) and **DFlash2 speculative decoding** (`SPEC_METHOD=dflash`) enabled by default. **If you cloned the repo before commit [`351192a`](https://github.com/roboterax/Fast-RUA/commit/351192a) (Dec 9, 2026), please run `git pull`** — earlier README evaluation commands were already valid, whereas the older standalone `examples/eval/` scripts were separate Ray/veRL cluster recipes (`enable_thinking=true`, without DFlash2) that could be confused with the 3D `rua_harness` workflow and run much slower.
- **[2026-12-09]** We released the 50:50 VQA co-training teacher dataset **Fast-RUA-SFT-VQA** (`100,722` thinking-mode VQA turns filtered to `<= 8,192` answer tokens from FineVision & LLaVA-OneVision-1.5) on [Hugging Face](https://huggingface.co/datasets/Haodong082399/Fast-RUA-SFT-VQA) and [ModelScope](https://www.modelscope.cn/datasets/haodong123/Fast-RUA-SFT-VQA).
- **[2026-12-07]** We released the simulation Action SFT dataset **Fast-RUA-SFT-Action** (33,932 train + 255 val concise decision turns across LIBERO/LIBERO-PRO, RoboCasa, RoboTwin 2.0, and RoboDojo) on [Hugging Face](https://huggingface.co/datasets/Haodong082399/Fast-RUA-SFT-Action) and [ModelScope](https://www.modelscope.cn/datasets/haodong123/Fast-RUA-SFT-Action), along with the unified episode-to-SFT exporter (`sft/scripts/export_episodes_to_sft.py`).
- **[2026-12-07]** We released **Fast-RUA-Qwen4-35B-A3B-SFT** on [Hugging Face](https://huggingface.co/zhide730/Fast-RUA-Qwen4-35B-A3B-SFT) and [ModelScope](https://www.modelscope.cn/models/zhide730/Fast-RUA-Qwen4-35B-A3B-SFT), with a higher RoboLab success rate and less than half the median inference latency of **Fast-RUA-27B-SFT**.
- **[2026-12-05]** We open-sourced the full Fast-RUA training/inference codebase and released all 5 model checkpoints (**27B-RL**, **27B-Real**, **27B-SFT**, **9B-SFT**, **4B-SFT**) on [Hugging Face](https://huggingface.co/collections/Haodong082399/fast-rua-6b13c0b0edd1cd05b2ad2935) and [ModelScope](https://www.modelscope.cn/collections/haodong123/Fast-RUA).
- **[2026-12-04]** Our [paper](https://arxiv.org/abs/2612.06021) and [project page](https://roboterax.github.io/Fast-RUA/) are now available.
-->

## Overview

> [!IMPORTANT]
> **🤖 TL;DR — Build Your Own RUA**
>
> Fast-RUA is a **fully open-source pipeline** that helps you build your own robot-use agent (RUA), **deploy it locally**, and **run it in real time!**
>
> **What this repo contains:**
>
> - **[GPT teacher trajectories](#datasets):** All GPT-generated teacher trajectories used for training.
> - **[General VQA data](#datasets):** General-purpose VQA data for co-training.
> - **[Harness](harness/):** A unified harness with code-as-action and 3D perception tools.
> - **[SFT](sft/) + [RL](rl/) code:** The complete supervised fine-tuning and online reinforcement learning codebase.
> - **[Model checkpoints](#model-checkpoints):** SFT checkpoints at multiple model sizes, plus RL and real-robot checkpoints.
>
> **Recommended Minimum Computational Resources:**
>
> - **Inference:** RTX 4090 / 5090.
> - **Post-training:**
>   - **Qwen 4B / 9B models:** 2–4 nodes A100 GPUs.
>   - **Qwen 27B models:** 2–4 nodes H100 GPUs.

**TL;DR — Method & Results:** Built on **Qwen3.8-27B**, Fast-RUA combines **3D perception**, **SFT on concise expert traces**, and **simulation RL** to enable **sub-second tool calls**, **efficient post-training**, and **zero-shot transfer** to unseen simulation tasks and long-horizon real-world tasks.

<p align="center">
  <a href="https://roboterax.github.io/Fast-RUA/assets/paper/fast-rua-overview.webp"><img src="https://roboterax.github.io/Fast-RUA/assets/paper/fast-rua-overview.webp" alt="Fast-RUA overview: simulation post-training, efficient robot-use decisions, and transfer to a physical robot." width="75%"></a>
</p>

See the [project page](https://roboterax.github.io/Fast-RUA/) for the method, experiments, and robot demonstrations.

## Installation

Fast-RUA separates its runtimes cleanly into modular environments (using a PEAR-style `scripts/install.sh` pinned installer under a shared `WORK_DIR`, plus standalone benchmark setup scripts under `harness/scripts/setup/`):

```bash
# 1. 3D perception & control harness (+ SAM3 service)
pip install -r harness/requirements.txt

# 2. RL training, vLLM serving & pinned simulator runtimes (brings its own uv + micromamba)
export WORK_DIR=/path/to/fast-rua-work
bash scripts/install.sh libero_run    # verl + LIBERO + GPU verification (or: verl, server, robolab, robodojo)

# 3. Optional standalone benchmark venvs for 3D rua_harness evaluation (creates harness/.venvs/bench-*)
bash harness/scripts/setup/setup_libero.sh
bash harness/scripts/setup/setup_robocasa.sh
bash harness/scripts/setup/setup_robotwin.sh
```

See [`docs/getting_started/installation.md`](docs/getting_started/installation.md) for the full target table (`verl`, `server`, `robolab`, `robodojo`, `evalscope`, `rua_harness_host`, etc.), CPU-node build instructions, SFT / DFlash2 serving requirements, and [`harness/config/env.example.sh`](harness/config/env.example.sh) environment variables.

## Quick Start

[All model checkpoints](#model-checkpoints) · [All datasets](#datasets) · [Detailed setup](docs/getting_started/quickstart.md)

### 1. LIBERO Evaluation

Download: [Fast-RUA-27B-RL](https://huggingface.co/Haodong082399/Fast-RUA-27B-RL) · [SAM3](https://huggingface.co/facebook/sam3) · [DFlash2 draft](https://huggingface.co/z-lab/Qwen3.8-27B-DFlash2). Use the local paths in the command below.

Run a LIBERO episode with local serving ([configuration and multi-node evaluation](docs/getting_started/quickstart.md#libero-evaluation)):

```bash
# One-click single-node evaluation via 3D rua_harness (add MODE=batch for full sweeps)
MODEL_PATH=./checkpoints/Fast-RUA-27B-RL \
DRAFT_MODEL=./checkpoints/Qwen3.8-27B-DFlash2 \
SAM3_CHECKPOINT_PATH=/path/to/sam3.pt \
TASK=libero_spatial_t0 SEED=0 \
  bash examples/eval/eval_libero.sh
```

### 2. RoboLab-120 & Multi-Simulator Evaluation

Reuse the [Fast-RUA-27B-RL](https://huggingface.co/Haodong082399/Fast-RUA-27B-RL), [SAM3](https://huggingface.co/facebook/sam3), and [DFlash2 draft](https://huggingface.co/z-lab/Qwen3.8-27B-DFlash2) checkpoints from the LIBERO example.

Evaluate zero-shot transfer on **[RoboLab](https://github.com/NVlabs/RoboLab)-120** ([configuration and batch runs](docs/getting_started/quickstart.md#robolab-120-evaluation)):

```bash
# Run a single RoboLab episode
MODEL_PATH=./checkpoints/Fast-RUA-27B-RL \
DRAFT_MODEL=./checkpoints/Qwen3.8-27B-DFlash2 \
SAM3_CHECKPOINT_PATH=/path/to/sam3.pt \
WORK_DIR=/path/to/fast-rua-work \
TASK=AnimalsInBinTask SEED=0 \
  bash examples/eval/eval_robolab.sh
```

For **RoboTwin 2.0**, **RoboCasa**, and **RoboDojo**, see the [benchmark guide](docs/getting_started/quickstart.md#other-simulation-benchmarks).

### 3. Real-Robot Deployment (PiPER Dual-Arm)

This repository includes a dual-arm PiPER adapter for ROS 2 Humble. It reuses an already-running `piper_ros` driver and exposes the Fast-RUA `robot.*` interface for state, RGB-D perception, read-only motion previews, and guarded control. Fast-RUA does **not** configure CAN, enable the arms, or launch the vendor driver.

The tested deployment is split between a robot workstation and a GPU workstation:

- **Robot workstation:** ROS 2 Humble, the PiPER ROS workspace and driver, three RGB-D camera streams, the Fast-RUA checkout, and the Python 3.11 harness environment.
- **GPU workstation:** the Fast-RUA checkpoint, vLLM, and SAM3. The robot workstation reaches the model gateway and SAM3 through local SSH forwards on ports `48710` and `18300`.

#### 1. Configure the robot workstation

Install and build `piper_ros` for the robot first. Start its verified dual-arm launch separately, then confirm that both arms and all three cameras publish the topics configured in [`harness/config/piper.example.json`](harness/config/piper.example.json). The shipped adapter expects ROS 2 Humble for the system-Python ROS process and Python 3.11 for the Fast-RUA harness.

Create the harness environment and local environment file:

```bash
export FAST_RUA_PIPER_ROOT="$PWD"
export FAST_RUA_PIPER_DATA="/path/to/fast_rua_piper_data"
python3.11 -m venv "$FAST_RUA_PIPER_DATA/envs/fast_rua_piper_harness"
"$FAST_RUA_PIPER_DATA/envs/fast_rua_piper_harness/bin/pip" install -r harness/requirements.txt

cp harness/config/piper.env.example.sh harness/config/piper.env.sh
```

Edit the ignored `harness/config/piper.env.sh` for the machine. Set `FAST_RUA_PIPER_ROOT`, `FAST_RUA_PIPER_DATA`, `PIPER_ROS_WS`, `RUA_HARNESS_PYTHON`, `PIPER_ROS_SETUP`, and `PIPER_FCL_PATH` to the local checkout, data directory, built PiPER workspace, Python 3.11 interpreter, ROS overlay, and Python 3.10-compatible `python-fcl` module respectively. The example file contains placeholder paths. Keep this local file and hardware calibration data out of Git.

The adapter also expects the operator-reviewed calibration bundle outside the repository:

```text
$FAST_RUA_PIPER_DATA/
└── calibration/
    ├── piper_motion.json
    └── archive/2026-12-18-joint-sdqkt6b0/piper_observer.joint-trial.json
```

The archived observer profile is checked against a SHA-256 pinned in the adapter. `piper_motion.json` must contain the matching calibration review and workspace frame. The public repository does not contain these robot-specific calibration files. A different PiPER rig needs its own calibration and corresponding review before motion can be enabled. The JSON example is a topic and hardware reference, not a substitute for calibrated transforms.

#### 2. Verify read-only access

Check the local harness without ROS, then inspect live dual-arm feedback. Both commands are read-only:

```bash
./examples/eval/eval_piper.sh --demo --check

ALLOW_MOTION=0 ./examples/eval/eval_piper.sh --robot \
  --cell 'print(robot.state())'
```

After verifying the three RGB-D streams, use `--with-cameras` for synchronized camera observations:

```bash
ALLOW_MOTION=0 ./examples/eval/eval_piper.sh --robot --with-cameras \
  --cell 'print(robot.state()); print(robot.look("head"))'
```

The `--robot` path stays read-only unless motion is explicitly enabled. Reports and screenshots are written under `$FAST_RUA_PIPER_DATA/runs/`, outside the Git repository.

#### 3. Start model and SAM3 services on the GPU workstation

Use a Fast-RUA checkpoint and SAM3 checkpoint available on the GPU workstation. The PiPER task runner currently expects the served model name `fast-rua-qwen27b` and local service ports `48710` and `18300`:

```bash
SERVED_NAME=fast-rua-qwen27b \
MODEL_PATH=/path/to/Fast-RUA-27B-Real \
SPEC_METHOD=none \
SAM3_CHECKPOINT_PATH=/path/to/sam3.pt \
  bash examples/eval/start_eval_server.sh
```

`SPEC_METHOD=none` runs standard vLLM. To use DFlash2, set `SPEC_METHOD=dflash` and provide `DRAFT_MODEL` as documented in [`examples/eval/README.md`](examples/eval/README.md). Keep the server running while tasks are active.

#### 4. Forward services to the robot workstation

On the robot workstation, open a dedicated terminal and keep the SSH tunnel alive:

```bash
REMOTE_HOST=user@gpu-workstation REMOTE_PORT=22 \
  bash examples/eval/connect_remote_server.sh
```

Verify both local endpoints before running a task:

```bash
curl -fsS http://127.0.0.1:48710/health
curl -fsS http://127.0.0.1:18300/health
```

#### 5. Run a read-only model task, then enable motion deliberately

Start with `ALLOW_MOTION=0`. The model can inspect camera images and issue motion previews, while the PiPER adapter will not publish arm or gripper commands:

```bash
ALLOW_MOTION=0 ./examples/eval/eval_piper.sh \
  --robot --with-cameras --sam3 \
  --task "Inspect the tabletop and describe the objects."
```

Live motion requires both the operator-reviewed `piper_motion.json` to allow motion and an explicit `ALLOW_MOTION=1`. Only after checking the workspace, clearances, and calibration on the physical setup, run:

```bash
ALLOW_MOTION=1 ./examples/eval/eval_piper.sh \
  --robot --with-cameras --sam3 \
  --task "Pick up the target object and place it in the tray."
```

The wrapper adds the required `--allow-motion` flag when `ALLOW_MOTION=1`. For a guarded free-space check on one arm, the optional smoke test requires the same environment variable and an explicit arm selection:

```bash
ALLOW_MOTION=1 ./examples/eval/piper_stage_b_smoke.sh --arm left
```

The smoke test moves the selected arm up and down by 3 cm and returns it to the session start pose. Add `--with-gripper` only when the gripper area is clear. Keep people and objects outside the tested motion path and supervise the robot throughout.

#### 6. Run the PiPER test suite

With ROS 2 Humble, the PiPER ROS overlay, the Python 3.11 environment, and `PIPER_FCL_PATH` configured, run:

```bash
bash harness/scripts/test_piper.sh
```

The script runs ROS, driver, and collision tests with system Python, then runs the harness tests with the configured Python 3.11 interpreter.

#### PiPER interface and limits

The adapter provides the Fast-RUA `robot.*` contract, including `state`, `goto`, `arc`, `gripper`, `home`, `wait`, camera access, and 3D perception tools. Its motion layer checks the pinned calibration review, workspace and table limits, path collision constraints, and a single-process lock before sending commands. The complete adapter is under [`harness/src/rua_harness/real/piper/`](harness/src/rua_harness/real/piper/), with configuration and task examples under [`harness/config/`](harness/config/) and [`harness/skills/piper/`](harness/skills/piper/).

### 4. Real-Robot Testing (Franka FR3)

Download: [Fast-RUA-27B-Real](https://huggingface.co/Haodong082399/Fast-RUA-27B-Real) · [SAM3](https://huggingface.co/facebook/sam3) · [DFlash2 draft](https://huggingface.co/z-lab/Qwen3.8-27B-DFlash2).

Test Fast-RUA on **Franka FR3 + Robotiq 2F-85** ([setup and calibration](docs/real_robot.md)):

```bash
# 1) Read-only camera & safety check (default; no robot motion)
ROBOT_CONFIG=harness/config/fr3.local.json \
  bash examples/eval/eval_franka_real.sh

# 2) Run a task (press 'q' or Ctrl+C to stop)
ALLOW_MOTION=1 \
MODEL_PATH=./checkpoints/Fast-RUA-27B-Real \
DRAFT_MODEL=./checkpoints/Qwen3.8-27B-DFlash2 \
SAM3_CHECKPOINT_PATH=/path/to/sam3.pt \
ROBOT_CONFIG=harness/config/fr3.local.json \
TASK_SKILL=write_whiteboard_math \
TASK="Solve the equation on the whiteboard and write the answer." \
  bash examples/eval/eval_franka_real.sh
```

See the [deployment guide](docs/real_robot.md) for remote serving and task skills, or the [adaptation guide](docs/real_robot_adaptation.md) for other single- or dual-arm robots.

### 5. SFT Training on Teacher Trajectories (`sft/`)

Base model: [Qwen3.8-27B](https://huggingface.co/Qwen/Qwen3.8-27B).

Download [Fast-RUA-SFT-Action](https://huggingface.co/datasets/Haodong082399/Fast-RUA-SFT-Action) and extract its image shards into the dataset directory. For optional 50:50 VQA co-training, add [Fast-RUA-SFT-VQA](https://huggingface.co/datasets/Haodong082399/Fast-RUA-SFT-VQA). See [all datasets](#datasets) for the reasoning variant and ModelScope downloads.

```bash
export MODEL_PATH=/path/to/Qwen3.8-27B
export DATA_DIR=/path/to/action-sft-dataset
export TEACHER_DATA=/path/to/vqa-teacher-answer8k   # optional: enables 50:50 VQA co-training
export OUTPUT_DIR=./runs/fast-rua-qwen27b-sft

# Dry-run dataset & supervision boundary check (no GPU required)
bash sft/scripts/run_sft_qwen27b.sh --check-data

# Launch multi-GPU DeepSpeed ZeRO-2 SFT (Qwen3.8-27B)
bash sft/scripts/run_sft_qwen27b.sh

# Optional: Qwen3.5-4B (2x8 GPUs) or Qwen3.5-9B (4x8 GPUs)
bash sft/scripts/run_sft_qwen35.sh 4B   # or: 9B
```

See [`sft/README.md`](sft/README.md) for dataset formatting, VQA teacher preparation, and 4B/9B/27B training details.

### 6. Online RL Training on LIBERO (`rl/`)

Start from your SFT checkpoint or [Fast-RUA-27B-SFT](https://huggingface.co/Haodong082399/Fast-RUA-27B-SFT). Launch [SAM3](https://huggingface.co/facebook/sam3) and run online GRPO RL across all four [LIBERO](https://github.com/Lifelong-Robot-Learning/LIBERO) suites:

```bash
pip install -r harness/requirements.txt
SAM3_CHECKPOINT_PATH=/path/to/sam3.pt bash harness/scripts/sam3_service.sh start 0 18300

export MODEL=/path/to/fast-rua-sft-checkpoint
export WORK_DIR=/path/to/fast-rua-work
export RUA_HARNESS_BENCH=libero   # or libero_robotiq

bash rl/scripts/run_rl_libero.sh
```

See [`rl/README.md`](rl/README.md) for multi-node rollout setup (`rl/scripts/start_rollout_node.sh`).

## Model Checkpoints

All Fast-RUA checkpoints are released in standard Hugging Face `safetensors` format (with `config.json` and tokenizer/processor files) on both **Hugging Face** ([Fast-RUA Collection](https://huggingface.co/collections/Haodong082399/fast-rua-6b13c0b0edd1cd05b2ad2935)) and **ModelScope** ([Fast-RUA Collection](https://www.modelscope.cn/collections/haodong123/Fast-RUA)):

| Model | Backbone | Training Stage | Hugging Face | ModelScope |
| :--- | :--- | :--- | :--- | :--- |
| **Fast-RUA-27B-RL** *(Recommended — Sim)* | Qwen3.8-27B | SFT + Online GRPO RL (LIBERO, 44 updates) | [Download](https://huggingface.co/Haodong082399/Fast-RUA-27B-RL) | [Download](https://www.modelscope.cn/models/haodong123/Fast-RUA-27B-RL) |
| **Fast-RUA-27B-Real** *(Recommended — Real FR3)* | Qwen3.8-27B | SFT + Custom Simulation Environments (for real FR3) | [Download](https://huggingface.co/Haodong082399/Fast-RUA-27B-Real) | [Download](https://www.modelscope.cn/models/haodong123/Fast-RUA-27B-Real) |
| **Fast-RUA-27B-SFT** | Qwen3.8-27B | Concise SFT + 50:50 VQA Co-Training | [Download](https://huggingface.co/Haodong082399/Fast-RUA-27B-SFT) | [Download](https://www.modelscope.cn/models/haodong123/Fast-RUA-27B-SFT) |
| **Fast-RUA-Qwen4-35B-A3B-SFT** | Qwen4-35B-A3B | Concise SFT + 50:50 VQA Co-Training | [Download](https://huggingface.co/zhide730/Fast-RUA-Qwen4-35B-A3B-SFT) | [Download](https://www.modelscope.cn/models/zhide730/Fast-RUA-Qwen4-35B-A3B-SFT) |
| **Fast-RUA-9B-SFT** | Qwen3.5-9B | Concise SFT + 50:50 VQA Co-Training | [Download](https://huggingface.co/Haodong082399/Fast-RUA-9B-SFT) | [Download](https://www.modelscope.cn/models/haodong123/Fast-RUA-9B-SFT) |
| **Fast-RUA-4B-SFT** | Qwen3.5-4B | Concise SFT + 50:50 VQA Co-Training | [Download](https://huggingface.co/Haodong082399/Fast-RUA-4B-SFT) | [Download](https://www.modelscope.cn/models/haodong123/Fast-RUA-4B-SFT) |

- **3D Perception Backbone**: [SAM3 (`facebook/sam3`)](https://huggingface.co/facebook/sam3)
- **DFlash2 Draft Model**: [`z-lab/Qwen3.8-27B-DFlash2`](https://huggingface.co/z-lab/Qwen3.8-27B-DFlash2)

```bash
# Download from Hugging Face
huggingface-cli download Haodong082399/Fast-RUA-27B-RL --local-dir ./checkpoints/Fast-RUA-27B-RL
huggingface-cli download z-lab/Qwen3.8-27B-DFlash2 --local-dir ./checkpoints/Qwen3.8-27B-DFlash2

# Or download Fast-RUA checkpoints from ModelScope
modelscope download --model haodong123/Fast-RUA-27B-RL --local_dir ./checkpoints/Fast-RUA-27B-RL
```

## Datasets

| Dataset | Description | Hugging Face | ModelScope |
| :--- | :--- | :--- | :--- |
| **Fast-RUA-SFT-Action** (used in paper) | Action SFT data with direct tool call | [Download](https://huggingface.co/datasets/Haodong082399/Fast-RUA-SFT-Action) | [Download](https://www.modelscope.cn/datasets/haodong123/Fast-RUA-SFT-Action) |
| **Fast-RUA-SFT-Action-Reasoning** | Action SFT data with concise reasoning before tool calls | [Download](https://huggingface.co/datasets/zhide730/Fast-RUA-SFT-Action-Reasoning) | [Download](https://www.modelscope.cn/datasets/zhide730/Fast-RUA-SFT-Action-Reasoning) |
| **Fast-RUA-SFT-VQA** | Teacher data for optional 50:50 VQA co-training | [Download](https://huggingface.co/datasets/Haodong082399/Fast-RUA-SFT-VQA) | [Download](https://www.modelscope.cn/datasets/haodong123/Fast-RUA-SFT-VQA) |

See [`sft/README.md`](sft/README.md) for data preparation and training details.

## Features

- **Full SFT + Online RL Infrastructure for Different VLM Backbones**: End-to-end SFT and online RL post-training infrastructure supporting multiple VLM backbones and model scales (**Qwen3.8-27B**, **Qwen3.5-9B**, **Qwen3.5-4B**), designed to extend cleanly to additional VLM foundation models.
- **Unified 3D Perception & Control Harness (`harness/`)**: Shared Python 3D perception and control interface supporting multiple simulation environments and physical robot deployment.
- **Real-Time Local Serving (`serving/`)**: Production-ready local vLLM (`serve_vllm.sh`) with `<1 s` DFlash2 speculative decoding by default (`SPEC_METHOD=dflash|mtp|none`, `serve_dflash.py`) and a local capture gateway (`local_gateway.py`).

## Repository Structure

```text
Fast-RUA/
├── harness/        # 3D perception & control Python harness (`src/rua_harness`, SAM3, prompts, sim & FR3 backends)
├── sft/            # Concise robot-use SFT + 50:50 VQA co-training, data preparation, DeepSpeed configs
├── rl/             # Online GRPO RL & LIBERO/RoboLab evaluation launchers
├── serving/        # Local vLLM serving with <1s DFlash2 speculative decoding (default) / MTP / standard vLLM, gateway
├── src/            # Core distributed RL, rollout & environment engine (`fast_rua`)
├── 3rdparty/       # Third-party RL patches (verl, LMCache)
├── scripts/        # Environment installation, checkpoint export & Ray cluster utilities
├── examples/       # Base model training & benchmark evaluation examples
└── docs/           # Installation and quickstart guides
```

## TODO

- [x] Release full SFT, online RL, local serving, and real-robot FR3 harness code
- [x] Release Fast-RUA model checkpoints (`27B-RL`, `27B-Real`, `27B-SFT`, `9B-SFT`, `4B-SFT`) on Hugging Face and ModelScope
- [ ] Explore and support additional open-source VLM foundation backbones with our SFT + RL infrastructure

## Community

[Fast-RUA WeChat groups · 微信交流群](https://roboterax.github.io/Fast-RUA/join/?v=12077c0d#group-4)

You're welcome to scan the QR code for **Group 4** to ask questions and join the discussion. **Groups 1, 2, and 3** each have over 200 members and require an invitation from a current member.

可以扫码加入**四群**交流提问。**一群、二群和三群**均已超过 200 人，需由群成员邀请加入。

<p>
  <a href="https://roboterax.github.io/Fast-RUA/join/?v=12077c0d#group-4"><img src="https://roboterax.github.io/Fast-RUA/join/group-4.jpg?v=12077c0d" alt="Fast-RUA 交流群（四群）· Scan to join Group 4" width="23%" align="top"></a>
  <a href="https://roboterax.github.io/Fast-RUA/join/#group-3"><img src="https://roboterax.github.io/Fast-RUA/join/group-3.jpg?v=f6ad47c1" alt="Fast-RUA 交流群（三群）· Group 3 is invitation-only" width="23%" align="top"></a>
  <a href="https://roboterax.github.io/Fast-RUA/join/#group-2"><img src="https://roboterax.github.io/Fast-RUA/join/group.jpg?v=aacf0ec3" alt="Fast-RUA 交流群（二群）· Group 2 is invitation-only" width="23%" align="top"></a>
  <a href="https://roboterax.github.io/Fast-RUA/join/#group-1"><img src="https://roboterax.github.io/Fast-RUA/join/group-1.jpg?v=1cd5161a" alt="Fast-RUA 交流群（一群）· Group 1 is invitation-only" width="23%" align="top"></a>
</p>

## Acknowledgements & License

This repository is licensed under the **Apache License 2.0** (see [`LICENSE`](LICENSE) and [`NOTICE`](NOTICE)).

We gratefully acknowledge the open-source projects that made Fast-RUA possible:
- Our distributed RL training and rollout codebase builds upon **[PEAR](https://github.com/mit-han-lab/pear)** (MIT-Han-Lab).
- Our 3D perception and control harness architecture builds upon **[HexaShell](https://github.com/HexaFuture/HexaShell)**.
- We also thank the teams behind **[Qwen3.8-27B](https://huggingface.co/Qwen/Qwen3.8-27B)**, **[vLLM](https://github.com/vllm-project/vllm)**, **[SAM3](https://github.com/facebookresearch/sam3)**, **[verl](https://github.com/volcengine/verl)**, **[LMCache](https://github.com/LMCache/LMCache)**, **[LIBERO](https://github.com/Lifelong-Robot-Learning/LIBERO)**, **[LIBERO-PRO](https://github.com/Zxy-MLlab/LIBERO-PRO)**, **[RoboDojo](https://github.com/RoboDojo-Benchmark/RoboDojo)**, **[RoboTwin 2.0](https://github.com/RoboTwin-Platform/RoboTwin)**, **[RoboCasa](https://github.com/robocasa/robocasa)**, and **[RoboLab](https://github.com/NVlabs/RoboLab)**.

## Citation

If you find Fast-RUA useful in your research, please cite our [paper](https://arxiv.org/abs/2612.06021)
([BibTeX](CITATION.bib)):

```bibtex
@misc{guo2026fastrua,
  title = {Fast-RUA: Post-Training a Real-Time Robot-Use Agent},
  author = {Yanjiang Guo and Haodong Yan and Zhide Zhong and Tun Ban and
            Xiang Ji and Chenxin Liu and Yichen Liu and Qingzhou Lu and
            Yibo Ma and Chengming Shi and Qingyuan Yang and Puzhen Yuan and
            Shunkai Zhou and Xiang Zhu and Haoang Li and Jianyu Chen},
  year = {2026},
  eprint = {2612.06021},
  archivePrefix = {arXiv},
  primaryClass = {cs.RO},
  url = {https://arxiv.org/abs/2612.06021}
}
```
