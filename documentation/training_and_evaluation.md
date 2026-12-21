# Training & Evaluation Guide

Run all commands from the repository root (`so101-manipulation-lab/`).

## Evaluation (Pre-Trained Checkpoints)

```bash
# 3-Zone Precision Reaching (500 targets)
python evaluation/evaluate_reaching.py --episodes 500

# Pick-and-Lift with randomized cube placement (200 episodes)
python evaluation/evaluate_pick_and_lift.py --episodes 200 --randomize-cube-place

# Interactive MuJoCo rendering (1.0x real-time pacing)
python evaluation/evaluate_reaching.py --render --speed 1.0 --episodes 10
python evaluation/evaluate_pick_and_lift.py --render --speed 1.0 --episodes 10 --randomize-cube-place
```

## Diagnostics

```bash
# Part A: Joint sweep tracking & workspace envelope
python diagnostics/joint_sanity_check.py

# Stability diagnostics (Test A passive resonance + Test B active policy jitter)
python diagnostics/diagnose_stability.py \
  --model models/so101/pick_lift/pick_lift_model.zip \
  --vecnorm models/so101/pick_lift/vecnormalize.pkl \
  --episodes 5
```

## Training from Scratch

```bash
# Part B1: Reaching policy
python training/train_reaching.py --timesteps 300000 --envs 8

# Part B2: Pick-and-lift policy
python training/train_pick_and_lift.py --timesteps 1200000 --envs 8

# Monitor TensorBoard logs
tensorboard --logdir logs/
```

## Automated Tests

```bash
pytest tests -v
```

