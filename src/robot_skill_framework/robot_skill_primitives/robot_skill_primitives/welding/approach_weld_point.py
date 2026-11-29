from robot_skill_primitives.primitive_base import PrimitiveBase
from robot_skill_primitives.motion.move_linear import MoveLinear


class ApproachWeldPoint(PrimitiveBase):
    """Primitive for approaching a welding point."""

    def __init__(self, planner):
        super().__init__(planner, "approach_weld_point")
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
        velocity_scaling=0.5,
        acceleration_scaling=0.5,
    ):
        """Move linearly to the welding point."""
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
