from robot_skill_primitives.primitive_base import PrimitiveBase


class MovePose(PrimitiveBase):
    """Primitive for Cartesian pose motion."""

    def __init__(self, planner):
        super().__init__(
            planner,
            "move_pose",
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
    ):
        """Move to a Cartesian target pose."""
        return self._planner.move_to_pose(
            x,
            y,
            z,
            qx,
            qy,
            qz,
            qw,
        )
