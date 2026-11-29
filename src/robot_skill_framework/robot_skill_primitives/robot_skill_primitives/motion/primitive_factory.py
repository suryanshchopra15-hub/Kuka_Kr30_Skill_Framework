from robot_skill_primitives.motion.move_joint import MoveJoint
from robot_skill_primitives.motion.move_pose import MovePose
from robot_skill_primitives.motion.move_linear import MoveLinear
from robot_skill_primitives.utility.wait import Wait
from robot_skill_primitives.welding.start_welding import StartWelding
from robot_skill_primitives.welding.approach_weld_point import ApproachWeldPoint
from robot_skill_primitives.welding.stop_welding import StopWelding


class PrimitiveFactory:
    """Create the available primitives for a planner."""

    def __init__(self, planner, welding_process=None):
        self._planner = planner
        self._welding_process = welding_process

    def create(self):
        """Return all registered primitives."""
        primitives = {
            "move_joint": MoveJoint(self._planner),
            "move_pose": MovePose(self._planner),
            "move_linear": MoveLinear(self._planner),
            "wait": Wait(self._planner),
        }

        primitives["approach_weld_point"] = ApproachWeldPoint(
            self._planner
        )

        if self._welding_process is not None:
            primitives.update(
                {
                    "start_welding": StartWelding(
                        self._planner,
                        self._welding_process,
                    ),
                    "stop_welding": StopWelding(
                        self._planner,
                        self._welding_process,
                    ),
                }
            )

        return primitives
