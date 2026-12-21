"""
SO-101 Source Utilities Package.

Subpackages:
    src.core           — runtime environment setup
    src.control        — Feetech STS3215 servo actuator model
    src.kinematics     — forward kinematics, Jacobian, and DLS IK solver
    src.simulation     — MuJoCo model mapping and config validation
    src.training_utils — TensorBoard metrics callbacks (imported directly to avoid
                         pulling in stable_baselines3 at package load time)
"""

from src.core.env_setup import configure_env
from src.control.feetech_actuator import FeetechSTS3215ActuatorGroup
from src.simulation.model_mapper import SO101ModelMapper
from src.kinematics.so101_kinematics import so101_damped_least_squares_ik

__all__ = [
    "configure_env",
    "FeetechSTS3215ActuatorGroup",
    "SO101ModelMapper",
    "so101_damped_least_squares_ik",
]
