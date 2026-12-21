# Setup Guide

## Prerequisites

- **Python:** 3.10 or 3.11 (verified with Python 3.11.9)
- **OS:** Windows, Linux, or macOS

## Installation

```bash
git clone https://github.com/Droid-DevX/so101-manipulation-lab.git
cd so101-manipulation-lab

python -m venv venv
# Windows (PowerShell)
.\venv\Scripts\activate
# Linux / macOS
source venv/bin/activate

pip install -r requirements.txt
```

## Verify Installation

```bash
python src/simulation/model_mapper.py
pytest tests -v
```

Expected:
- `SO101ModelMapper` validates all 6 joints, actuators, and force limits against `assets/so101/so101.xml`.
- `pytest tests -v` runs 84 collected tests (`56 passed, 28 skipped`).

## Platform Notes

- On Windows, `src/core/env_setup.py` (`configure_env()`) redirects `KERAS_HOME` and `MPLCONFIGDIR` to a safe temp directory and blocks accidental TensorFlow imports to prevent `PermissionError` under `%USERPROFILE%`.

