from robot_skill_manager.skills.base_skill import BaseSkill

from robot_skill_primitives.motion.move_joint import MoveJoint
from robot_skill_primitives.motion.move_linear import MoveLinear
from robot_skill_primitives.utility.wait import Wait


class ApproachAndInspectSkill(BaseSkill):
    """Composite skill for approach, inspection motion, and dwell."""

    def __init__(self, planner):
        self._move_joint = MoveJoint(planner)
        self._move_linear = MoveLinear(planner)
        self._wait = Wait(planner)

    def execute(
        self,
        joint_preset="ready",
        x=1.10,
        y=0.00,
        z=1.30,
        qx=0.0,
        qy=1.0,
        qz=0.0,
        qw=0.0,
        velocity_scaling=0.5,
        acceleration_scaling=0.5,
        dwell=1.0,
    ):
        """Execute the complete approach and inspection sequence."""
        if not self._move_joint.execute(
            preset=joint_preset
        ):
            return False

        if not self._move_linear.execute(
            x,
            y,
            z,
            qx,
            qy,
            qz,
            qw,
            velocity_scaling=velocity_scaling,
            acceleration_scaling=acceleration_scaling,
        ):
            return False

        return self._wait.execute(
            dwell
        )
