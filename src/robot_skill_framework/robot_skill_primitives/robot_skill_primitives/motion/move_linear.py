from robot_skill_primitives.primitive_base import PrimitiveBase


class MoveLinear(PrimitiveBase):
    """Primitive for linear Cartesian motion."""

    def __init__(self, planner):
        super().__init__(
            planner,
            "move_linear",
        )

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
        """Move linearly to a Cartesian target pose."""
        return self._planner.move_linear(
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
