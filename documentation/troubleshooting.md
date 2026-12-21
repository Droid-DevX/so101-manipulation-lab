# Troubleshooting & Known Findings

## Common Issues

1. **Windows `PermissionError` on `keras.json` or Matplotlib cache:**
   - All entry points call `src.core.env_setup.configure_env()` before importing `stable_baselines3` or `matplotlib`. If running a custom snippet, call `configure_env()` first.
2. **Module not found errors when running scripts:**
   - Run scripts from the repository root (e.g., `python evaluation/evaluate_reaching.py`), not from inside a nested folder without `PYTHONPATH`.
3. **MuJoCo mesh loading errors:**
   - Scene XMLs live in `assets/so101/` and use `<compiler meshdir="meshes"/>`, pointing to `assets/so101/meshes/`. Always load scenes via their path relative to the repo root (e.g., `assets/so101/pick_scene.xml`).

## Known Repository Findings

- **28 skipped tests in `tests/test_environments.py`:** These target deleted legacy modules (`environments.reward`, `environments.curriculum`) or the superseded `SO101PickPlaceEnv`. They remain skipped rather than deleted so historical test intent is preserved.
- **Guarded `src.curriculum_callback` import:** `src/training_utils/metrics_callback.py` previously imported `src.curriculum_callback` unconditionally, which does not exist in this copy. It now catches `ImportError` and sets `CurriculumCallback = None`.
- **Legacy paths inside stored evaluation JSONs:** `reports/evaluation_reach/reach_eval_metrics.json` and `reports/evaluation_pick_and_lift/pick_and_lift_eval_metrics.json` retain the original machine's `D:\Robotic Arm Pick and Place\...` path metadata. They were left untouched to avoid altering historical evaluation artifacts.
- **Stale master summary:** `reports/master_evaluation_summary.md` and `.json` reflect an older 2-episode run (33.33% reach, 0.00% pick-and-lift). Use the 500-target and 200-episode evaluation JSONs for benchmark reporting.
- **Pre-existing YAML mismatch fixed (comment/metadata only):** `configs/ppo_so101_config.yaml` previously listed `obs_dim: 36` (`SO101PickPlaceEnv`); it has been updated to `obs_dim: 26` to match the active `SO101PickLiftEnv` and `models/so101/pick_lift/training_metadata.json`.
- **`.gitignore` patterns:** Previously contained bare `.zip` and `.pkl` lines instead of `*.zip` and `*.pkl`. These are now commented examples so existing model checkpoints are not unintentionally hidden.

