# SO-101 Robotic Arm Manipulation

**MuJoCo Simulation & Reinforcement Learning Framework**

[![Python 3.10+](https://img.shields.io/badge/python-3.10+-blue.svg)](https://www.python.org/downloads/)
[![MuJoCo 3.1+](https://img.shields.io/badge/physics-MuJoCo%203.1+-orange.svg)](https://mujoco.org/)
[![Stable-Baselines3](https://img.shields.io/badge/RL-Stable--Baselines3-brightgreen.svg)](https://stable-baselines3.readthedocs.io/)
[![Gymnasium](https://img.shields.io/badge/environment-Gymnasium-darkblue.svg)](https://gymnasium.farama.org/)
[![Tests](https://img.shields.io/badge/pytest-56%20passed-success.svg)](tests/)

Modular reinforcement learning and simulation framework for the **SO-101 6-DOF manipulator** (5-DOF articulated arm + 1-DOF parallel gripper) actuated by **Feetech STS3215 serial bus smart servos** in [MuJoCo](https://mujoco.org/). Prepared for the **Muks Robotics — SO-101 Arm Manipulation** assignment.

> **Attribution:** This repository is reorganized, documented, and adapted from a shared/copied base project for the Muks Robotics assignment submission. No claim of independent authorship is made over the underlying copied codebase or pre-trained model weights.

---

## Table of Contents

- [Overview & Capabilities](#overview--capabilities)
- [System Architecture](#system-architecture)
- [Robot & Actuator Specifications](#robot--actuator-specifications)
- [Environments](#environments)
- [Reinforcement Learning Methodology](#reinforcement-learning-methodology)
- [Verified Experimental Results](#verified-experimental-results)
- [Visual Demonstrations](#visual-demonstrations)
- [Installation & Quick Start](#installation--quick-start)
- [Training, Evaluation & Diagnostics](#training-evaluation--diagnostics)
- [Configuration Guide](#configuration-guide)
- [Repository Structure](#repository-structure)
- [Documentation](#documentation)
- [Troubleshooting & Known Findings](#troubleshooting--known-findings)
- [Author & References](#author--references)

---

## Overview & Capabilities

The framework couples a 500 Hz MuJoCo rigid-body simulation and Feetech STS3215 servo dynamics model with 25 Hz Proximal Policy Optimization (PPO) policies implemented in Stable-Baselines3:

- **Part A — Actuator Modeling & Joint Verification:** Joint sweep diagnostics enforcing torque saturation, velocity rate-limiting, first-order servo lag, and 12-bit magnetic encoder quantization.
- **Part B1 — 3-Zone Goal-Conditioned Reaching (`SO101ReachingEnv`):** 21-D observation space, 5-D continuous joint-delta actions, stratified across bottom, medium, and high altitude target zones with a `< 10 mm` error and `>= 0.5 s` steady-hold gate.
- **Part B2 — Contact-Rich Pick-and-Lift (`SO101PickLiftEnv`):** 26-D observation space, 6-D continuous actions (5 arm deltas + gripper command), bilateral jaw contact enforcement, domain randomization, and a `>= 5 cm` lift with `>= 1.0 s` steady-hold gate.
- **Verification & Diagnostics:** Automated `pytest` suite (`tests/`), passive resonance and active policy jitter diagnostics (`diagnostics/diagnose_stability.py`), and Damped Least-Squares (DLS) inverse kinematics (`src/kinematics/so101_kinematics.py`).

---

## System Architecture

```mermaid
flowchart LR
    CFG["configs/\nso101_config.yaml\nppo_so101_config.yaml"] --> MAP["src/simulation/\nmodel_mapper.py"]
    XML["assets/so101/\nMJCF XMLs & meshes/"] --> MAP
    MAP --> ENV["environments/\nreaching/ & manipulation/"]
    ACT["src/control/\nfeetech_actuator.py"] --> ENV
    IK["src/kinematics/\nso101_kinematics.py"] --> TEST["tests/ & diagnostics/"]
    ENV --> TRN["training/\ntrain_reaching.py\ntrain_pick_and_lift.py"]
    TRN --> MOD["models/so101/\n*.zip & vecnormalize.pkl"]
    MOD --> EVL["evaluation/\nevaluate_reaching.py\nevaluate_pick_and_lift.py"]
    ENV --> EVL
    EVL --> REP["reports/\nCSVs, JSONs, PNGs, GIFs"]
```

For module-level design details, see [documentation/architecture.md](documentation/architecture.md).

---

## Robot & Actuator Specifications

All robot parameters are centralized in [configs/so101_config.yaml](configs/so101_config.yaml) and validated against the MJCF definitions in `assets/so101/`.

### Feetech STS3215 Servo Model (`src/control/feetech_actuator.py`)

| Parameter | Value | Modeling Detail |
|:---|:---|:---|
| Physics timestep (`dt_sim`) | `0.002 s` (`500 Hz`) | Contact integration and friction resolution |
| Policy timestep (`dt_policy`) | `0.040 s` (`25 Hz`) | 20 physics substeps per RL action |
| Nominal stall torque | `2.94 N·m` (7.4 V) | Clamped symmetrically to `[-2.94, +2.94] N·m` |
| Max velocity (model clamp) | `5.50 rad/s` | Substep target rate limit (`5.80 rad/s` in YAML spec) |
| First-order lag constant | `0.025 s` | Low-pass filter modeling servo response delay |
| Encoder resolution | `12-bit` (`4096` steps/rev) | Quantization helper (`~0.00153 rad` / `0.088°`) |
| PD gains | `Kp = 250.0`, `Kv = 12.0` | Closed-loop joint position tracking |

### Kinematic Joint Limits

| Index | Joint Name | Range (rad) | Approx. Range (deg) | Home Pose (rad) |
|:---:|:---|:---:|:---:|:---:|
| `0` | `shoulder_pan` | `[-1.91986, 1.91986]` | `[-110.0°, +110.0°]` | `0.00` |
| `1` | `shoulder_lift` | `[-1.74533, 1.74533]` | `[-100.0°, +100.0°]` | `-0.30` |
| `2` | `elbow_flex` | `[-1.69000, 1.69000]` | `[-96.8°, +96.8°]` | `0.30` |
| `3` | `wrist_flex` | `[-1.65806, 1.65806]` | `[-95.0°, +95.0°]` | `1.5708` |
| `4` | `wrist_roll` | `[-2.74385, 2.84121]` | `[-157.2°, +162.8°]` | `0.00` |
| `5` | `gripper` | `[-0.17453, 1.74533]` | `[-10.0°, +100.0°]` | `0.80` (open) |

---

## Environments

| Property | Part B1: `SO101ReachingEnv` | Part B2: `SO101PickLiftEnv` |
|:---|:---|:---|
| Module | `environments/reaching/reaching_env.py` | `environments/manipulation/pick_and_lift_env.py` |
| MJCF Scene | `assets/so101/reach_scene.xml` | `assets/so101/pick_scene.xml` |
| Observation Dim | `21-D` | `26-D` |
| Action Dim | `5-D` (arm joint deltas) | `6-D` (5 arm deltas + gripper command) |
| Workspace / Zones | Bottom `[0.015, 0.065] m`, Medium `[0.075, 0.180] m`, High `[0.190, 0.320] m` | Cube randomized in X/Y/yaw on table surface |
| Acceptance Gate | Error `< 10 mm`, held `>= 0.5 s` (13 steps @ 25 Hz) | Bilateral contact, lift `>= 5 cm`, held `>= 1.0 s` (25 steps @ 25 Hz) |

---

## Reinforcement Learning Methodology

Both tasks are trained with **PPO** (`Stable-Baselines3`) using normalized observations and rewards via `VecNormalize` (statistics stored alongside each checkpoint in `models/so101/`). Key hyperparameters from [configs/ppo_so101_config.yaml](configs/ppo_so101_config.yaml):

| Hyperparameter | Value | Notes |
|:---|:---|:---|
| Policy / Value Network | MLP `[256, 256]` (`Tanh`) | Separate actor (`pi`) and critic (`vf`) heads |
| Learning Rate | `3.0e-4` | Linear decay schedule |
| Rollout Horizon (`n_steps`) | `1024` | Per parallel worker |
| Batch Size / Epochs | `256` / `10` | Standard PPO minibatch optimization |
| Discount / GAE (`gamma`, `gae_lambda`) | `0.99`, `0.95` | Effective horizon ~100 steps (~4 s at 25 Hz) |
| Clip Range / Entropy / VF Coef | `0.20` / `0.005` / `0.50` | Gradient norm clipped at `0.50` |

**Note on checkpoints:** Existing trained models in `models/so101/` record sequential multi-seed runs in their `training_metadata.json` files (`seeds: [42, 123, 456]`, `n_envs: 4`; reaching: `909,312` total timesteps, pick-and-lift: `2,408,448` total timesteps).

---

## Verified Experimental Results

The tables below report the exact stored JSON outputs in `reports/` without modification.

### Part A — Joint Sanity Sweep

![Joint Sweep Tracking](reports/sanity_check/joint_sweep_tracking.png)
![Workspace End-Effector Trajectories](reports/sanity_check/workspace_ee_trajectories.png)

### Part B1 — 3-Zone Precision Reaching (500 Held-Out Targets)

Source: [reports/evaluation_reach/reach_eval_metrics.json](reports/evaluation_reach/reach_eval_metrics.json) (`base_seed: 2026`, `n_targets: 500`, `wall_time: 70.54 s`).

| Scope | Targets | Success Rate (%) | Final Error (mm) | Time to Reach (s) | Action Smoothness |
|:---|:---:|:---:|:---:|:---:|:---:|
| **Overall** | 500 | **99.60 ± 6.32** | **7.90 ± 2.25** | **3.03 ± 2.61** | **0.237 ± 0.024** |
| Bottom Zone | 156 | 98.72 ± 11.29 | 8.53 ± 2.30 | 5.09 ± 3.35 | 0.230 ± 0.021 |
| Medium Zone | 172 | 100.00 ± 0.00 | 7.54 ± 2.45 | 2.43 ± 1.95 | 0.244 ± 0.025 |
| High Zone | 172 | 100.00 ± 0.00 | 7.69 ± 1.86 | 1.79 ± 0.47 | 0.237 ± 0.025 |

- Mean episodic return: `1333.39 ± 1247.44`.

| Learning Curves | 500-Target Evaluation Distributions |
|:---:|:---:|
| ![Reach Learning Curves](reports/reach_single_model/reach_learning_curves.png) | ![Reach Evaluation Distributions](reports/evaluation_reach/reach_eval_distributions.png) |

### Part B2 — Pick-and-Lift (200 Held-Out Episodes)

Source: [reports/evaluation_pick_and_lift/pick_and_lift_eval_metrics.json](reports/evaluation_pick_and_lift/pick_and_lift_eval_metrics.json) (`base_seed: 50000`, `n_episodes: 200`, randomized cube placement enabled, `wall_time: 24.41 s`).

| Metric | Mean | Std | Unit |
|:---|:---:|:---:|:---:|
| Task Success Rate | **95.50** | ± 20.78 | % |
| Lift Target Attainment (`>= 5 cm`) | **99.50** | ± 7.07 | % |
| Bilateral Grasp Confirmation | **99.50** | ± 7.07 | % |
| Max Lift Height Gain | **8.89** | ± 0.97 | cm |
| Max Steady Hold Duration | **0.97** | ± 0.15 | s |
| Action Smoothness | **0.1449** | ± 0.0271 | delta |
| Episodic Return | **67.11** | ± 13.04 | reward |

- Recorded failure modes: `timeout_no_touch: 9`.
- Cube placement ranges observed: `X ∈ [0.2401, 0.2992] m`, `Y ∈ [-0.0853, 0.0895] m`, `yaw ∈ [-179.69°, +178.45°]`.

| Learning Curves | 200-Episode Evaluation Distributions |
|:---:|:---:|
| ![Pick-and-Lift Learning Curves](reports/pick_lift_single_model/pick_lift_learning_curves.png) | ![Pick-and-Lift Evaluation Distributions](reports/evaluation_pick_and_lift/pick_and_lift_eval_distributions.png) |

> **Note:** An earlier 2-episode summary remains preserved at [reports/master_evaluation_summary.md](reports/master_evaluation_summary.md) for historical completeness and does not represent the full 500-target / 200-episode evaluations above.

---

## Visual Demonstrations

Existing rollout recordings stored in `reports/videos/` (GIF format):

| Reaching (Success) | Pick-and-Lift (Success) |
|:---:|:---:|
| ![Reaching Demonstration](reports/videos/reaching_target.gif) | ![Pick-and-Lift Demonstration](reports/videos/Pick_and_lift.gif) |
| **Ablation (Reward Shaping Removed)** | **Failure Case — Reaching** |
| ![Ablation Study](reports/videos/Ablation.gif) | ![Failure Case Reach](reports/videos/Failure_reach.gif) |
| **Failure Case — Grasp Slip** | **Failure Case — Dynamic Bounce** |
| ![Failure Case Grasp Slip](reports/videos/failure_pick_lift_1.gif) | ![Failure Case Bounce](reports/videos/Failure_pick_lift_2.gif) |

---

## Installation & Quick Start

```bash
# Clone the repository
git clone https://github.com/Droid-DevX/so101-manipulation-lab.git
cd so101-manipulation-lab

# Create and activate a virtual environment
python -m venv venv
# Windows (PowerShell):
.\venv\Scripts\activate
# Linux / macOS:
source venv/bin/activate

# Install dependencies
pip install -r requirements.txt

# Validate robot model mapping and run automated tests
python src/simulation/model_mapper.py
pytest tests -v
```

See [documentation/setup.md](documentation/setup.md) for platform-specific setup notes.

---

## Training, Evaluation & Diagnostics

```bash
# Evaluation (uses pre-trained checkpoints in models/so101/)
python evaluation/evaluate_reaching.py --episodes 500
python evaluation/evaluate_pick_and_lift.py --episodes 200 --randomize-cube-place

# Interactive MuJoCo visualization
python evaluation/evaluate_reaching.py --render --speed 1.0 --episodes 10
python evaluation/evaluate_pick_and_lift.py --render --speed 1.0 --episodes 10 --randomize-cube-place

# Diagnostics
python diagnostics/joint_sanity_check.py
python diagnostics/diagnose_stability.py --model models/so101/pick_lift/pick_lift_model.zip --vecnorm models/so101/pick_lift/vecnormalize.pkl --episodes 5

# Training from scratch
python training/train_reaching.py --timesteps 300000 --envs 8
python training/train_pick_and_lift.py --timesteps 1200000 --envs 8
```

Detailed usage and reproduction notes: [documentation/training_and_evaluation.md](documentation/training_and_evaluation.md).

---

## Configuration Guide

| File | Purpose |
|:---|:---|
| [configs/so101_config.yaml](configs/so101_config.yaml) | MJCF paths (`assets/so101/*.xml`), simulation rates, joint limits, home pose, Feetech STS3215 specs, gripper/workspace bounds |
| [configs/ppo_so101_config.yaml](configs/ppo_so101_config.yaml) | PPO hyperparameters, network architecture, `VecNormalize` settings, logging frequencies |

---

## Repository Structure

```text
so101-manipulation-lab/
├── README.md
├── requirements.txt
├── .gitignore
├── configs/
│   ├── so101_config.yaml
│   └── ppo_so101_config.yaml
├── assets/
│   └── so101/
│       ├── so101.xml
│       ├── reach_scene.xml
│       ├── pick_scene.xml
│       └── meshes/                    # 18 STL mesh files
├── src/
│   ├── core/env_setup.py
│   ├── control/feetech_actuator.py
│   ├── kinematics/so101_kinematics.py
│   ├── simulation/model_mapper.py
│   └── training_utils/metrics_callback.py
├── environments/
│   ├── reaching/reaching_env.py
│   └── manipulation/pick_and_lift_env.py
├── training/
│   ├── train_reaching.py
│   └── train_pick_and_lift.py
├── evaluation/
│   ├── evaluate_reaching.py
│   └── evaluate_pick_and_lift.py
├── diagnostics/
│   ├── diagnose_stability.py
│   └── joint_sanity_check.py
├── tests/
│   ├── conftest.py
│   ├── test_environments.py
│   ├── test_kinematics.py
│   └── test_model_loading.py
├── documentation/
│   ├── setup.md
│   ├── architecture.md
│   ├── training_and_evaluation.md
│   ├── troubleshooting.md
│   └── reproduction.md
├── models/so101/
│   ├── reach/
│   └── pick_lift/
└── reports/
    ├── sanity_check/
    ├── reach_single_model/
    ├── evaluation_reach/
    ├── pick_lift_single_model/
    ├── evaluation_pick_and_lift/
    └── videos/
```

---

## Documentation

- [Setup Guide](documentation/setup.md)
- [Architecture Overview](documentation/architecture.md)
- [Training & Evaluation Guide](documentation/training_and_evaluation.md)
- [Troubleshooting & Known Findings](documentation/troubleshooting.md)
- [Original Reproduction Commands](documentation/reproduction.md)

---

## Troubleshooting & Known Findings

- **Skipped tests:** 28 tests in `tests/test_environments.py` are explicitly skipped because they reference removed legacy reward/curriculum modules or the superseded `SO101PickPlaceEnv`.
- **Legacy paths in stored JSONs:** Historical evaluation JSONs under `reports/` still record the original machine's `D:\Robotic Arm Pick and Place\...` path string; they were intentionally left unmodified to preserve original run records.
- **No `LICENSE` file:** No license file is included in this workspace, so no license badge is displayed.

See [documentation/troubleshooting.md](documentation/troubleshooting.md) for Windows cache handling and full technical notes.

---

## Author & References

- **Submitted by:** Ayush Tandon
- **Assignment:** SO-101 Arm Manipulation — Muks Robotics
- **GitHub:** [Droid-DevX](https://github.com/Droid-DevX)
- **Portfolio:** [https://droid-devx-portfolio.vercel.app/](https://droid-devx-portfolio.vercel.app/)
- **Repository:** [https://github.com/Droid-DevX/so101-manipulation-lab](https://github.com/Droid-DevX/so101-manipulation-lab) *(verify repository exists before submission)*

**External References:**
- [SO-ARM100 / SO-101 Hardware Repository](https://github.com/TheRobotStudio/SO-ARM100)
- [MuJoCo Documentation](https://mujoco.org/)
- [Stable-Baselines3 Documentation](https://stable-baselines3.readthedocs.io/)
- [Gymnasium Documentation](https://gymnasium.farama.org/)
