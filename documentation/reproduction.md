# SO-101 Arm Manipulation — Reproduction Commands

- **Assignment:** Muks Robotics — SO-101 Arm Manipulation
- **Submitted by:** Ayush Tandon
- **GitHub:** [Droid-DevX](https://github.com/Droid-DevX)
- **Portfolio:** [https://droid-devx-portfolio.vercel.app/](https://droid-devx-portfolio.vercel.app/)

```bash
# Evaluate 3-Zone Goal-Conditioned Precision Reaching (500 targets)
python evaluation/evaluate_reaching.py --episodes 500

# Evaluate Contact-Rich Pick-and-Lift with Random Cube Placement (200 episodes)
python evaluation/evaluate_pick_and_lift.py --episodes 200 --randomize-cube-place

# MuJoCo Simulation Visualization (Paced to 1.0x Real-Time Speed)
python evaluation/evaluate_reaching.py --render --episodes 10
python evaluation/evaluate_pick_and_lift.py --render --episodes 10 --randomize-cube-place
```
