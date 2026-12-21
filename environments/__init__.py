"""
SO-101 Gymnasium Environments Package.

Exposes the active task environments:
    SO101ReachingEnv — Part B1: goal-conditioned 3-zone reaching task
    SO101PickLiftEnv — Part B2: contact-rich pick-and-lift task
"""

from environments.reaching.reaching_env import SO101ReachingEnv
from environments.manipulation.pick_and_lift_env import SO101PickLiftEnv

__all__ = ["SO101ReachingEnv", "SO101PickLiftEnv"]
