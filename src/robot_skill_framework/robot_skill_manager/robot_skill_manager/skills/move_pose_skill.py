from robot_skill_manager.skills.base_skill import BaseSkill

from robot_skill_primitives.motion.move_pose import MovePose


class MovePoseSkill(BaseSkill):
    """High level skill for Cartesian pose motion."""

    def __init__(self, planner):
        self._move_pose = MovePose(planner)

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
        """Execute a parameterized Cartesian pose motion."""
        return self._move_pose.execute(
            x,
            y,
            z,
            qx,
            qy,
            qz,
            qw,
        )
