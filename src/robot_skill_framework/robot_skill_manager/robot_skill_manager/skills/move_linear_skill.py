from robot_skill_manager.skills.base_skill import BaseSkill

from robot_skill_primitives.motion.move_linear import MoveLinear


class MoveLinearSkill(BaseSkill):
    """High level skill for linear Cartesian motion."""

    def __init__(self, planner):
        self._move_linear = MoveLinear(planner)

    def execute(
        self,
        x,
        y,
        z,
        qx,
        qy,
        qz,
        qw,
        velocity_scaling=1.0,
        acceleration_scaling=1.0,
    ):
        """Execute a parameterized linear Cartesian motion."""
        return self._move_linear.execute(
            x,
            y,
            z,
            qx,
            qy,
            qz,
            qw,
            velocity_scaling=velocity_scaling,
            acceleration_scaling=acceleration_scaling,
        )
