from robot_skill_manager.skills.base_skill import BaseSkill

from robot_skill_primitives.motion.move_joint import MoveJoint


class MoveJointSkill(BaseSkill):
    """High level skill for joint space motion."""

    def __init__(self, planner):
        self._move_joint = MoveJoint(planner)

    def execute(
        self,
        preset=None,
        joint_positions=None,
        joint_names=None,
    ):
        """Execute a parameterized joint motion."""
        return self._move_joint.execute(
            preset=preset,
            joint_positions=joint_positions,
            joint_names=joint_names,
        )
