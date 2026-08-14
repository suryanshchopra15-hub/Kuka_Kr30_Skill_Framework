from robot_skill_manager.skills.base_skill import BaseSkill

from robot_skill_primitives.motion.move_joint import MoveJoint


class MoveHomeSkill(BaseSkill):
    """High level skill that moves the robot to its home preset."""

    def __init__(self, planner):
        self._move_joint = MoveJoint(planner)

    def execute(self):
        """Execute the home motion."""
        return self._move_joint.execute(
            preset="home"
        )
