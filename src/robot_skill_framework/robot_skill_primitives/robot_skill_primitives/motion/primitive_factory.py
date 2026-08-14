from robot_skill_primitives.motion.move_joint import MoveJoint
from robot_skill_primitives.motion.move_pose import MovePose
from robot_skill_primitives.motion.move_linear import MoveLinear
from robot_skill_primitives.utility.wait import Wait


class PrimitiveFactory:
    """Create the available primitives for a planner."""

    def __init__(self, planner):
        self._planner = planner

    def create(self):
        """Return all registered primitives."""
        return {
            "move_joint": MoveJoint(self._planner),
            "move_pose": MovePose(self._planner),
            "move_linear": MoveLinear(self._planner),
            "wait": Wait(self._planner),
        }
