from robot_skill_manager.skills.base_skill import BaseSkill

from robot_skill_primitives.motion.rotate_table import RotateTable


class RotateTableSkill(BaseSkill):
    """High level skill for rotary table motion."""

    def __init__(self, planner):
        self._rotate_table = RotateTable(planner)

    def execute(
        self,
        angle,
        duration=3.0,
    ):
        """Execute a parameterized rotary table motion."""
        return self._rotate_table.execute(
            angle=angle,
            duration=duration,
        )
