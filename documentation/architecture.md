# Architecture Overview

## Layered Package Design

The codebase is organized by responsibility:

- **`configs/`** — Centralized YAML definitions for robot kinematics, Feetech STS3215 actuator parameters, workspace bounds, and PPO hyperparameters.
- **`assets/so101/`** — MuJoCo MJCF robot/scene XML files (`so101.xml`, `reach_scene.xml`, `pick_scene.xml`) referencing local STL meshes in `assets/so101/meshes/` via `<compiler meshdir="meshes"/>`.
- **`src/core/`** — Runtime setup (`configure_env()`), cache redirection, and import guards.
- **`src/control/`** — `FeetechSTS3215ActuatorGroup` modeling first-order lag, velocity rate-limiting, internal PD loop, stall torque saturation (`±2.94 N·m`), and 12-bit encoder quantization.
- **`src/kinematics/`** — Forward kinematics, translational Jacobian, and Damped Least-Squares (DLS) IK solver with optional vertical posture constraint.
- **`src/simulation/`** — `SO101ModelMapper` resolving MuJoCo joint/qpos/dof/actuator indices explicitly by name and validating limits against `configs/so101_config.yaml`.
- **`src/training_utils/`** — TensorBoard callback (`PickPlaceMetricsCallback`).
- **`environments/`** — Gymnasium task environments:
  - `reaching/reaching_env.py` (`SO101ReachingEnv`, 21-D obs, 5-D act)
  - `manipulation/pick_and_lift_env.py` (`SO101PickLiftEnv`, 26-D obs, 6-D act)
- **`training/`** — SB3 PPO training scripts (`train_reaching.py`, `train_pick_and_lift.py`).
- **`evaluation/`** — Held-out deterministic evaluation and plotting scripts (`evaluate_reaching.py`, `evaluate_pick_and_lift.py`).
- **`diagnostics/`** — Joint sweep sanity check (`joint_sanity_check.py`) and actuator/policy stability diagnostics (`diagnose_stability.py`).
- **`tests/`** — Automated `pytest` suite covering model loading, kinematics, and Gymnasium API compliance.

## Control Loop Timing

- MuJoCo physics step: `dt = 0.002 s` (`500 Hz`)
- Substeps per RL action: `20`
- Policy execution frequency: `25 Hz` (`0.040 s`)

## Backward-Compatible Package Exports

Top-level `__init__.py` files in `src/` and `environments/` re-export the primary classes:

```python
from src import configure_env, FeetechSTS3215ActuatorGroup, SO101ModelMapper, so101_damped_least_squares_ik
from environments import SO101ReachingEnv, SO101PickLiftEnv
```

