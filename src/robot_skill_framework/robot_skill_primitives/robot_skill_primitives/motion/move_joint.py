from robot_skill_primitives.primitive_base import PrimitiveBase
from robot_skill_primitives.motion.skill_config import get_joint_config


class MoveJoint(PrimitiveBase):
    """Primitive for joint space motion."""

    def __init__(self, planner):
        super().__init__(
            planner,
            "move_joint",
        )

    def execute(
        self,
        preset=None,
        joint_positions=None,
        joint_names=None,
    ):
        """
        Execute a joint space motion.

        Either a named preset or explicit joint positions
        must be provided.
        """
        if preset is not None and joint_positions is not None:
            raise ValueError(
                "Provide either 'preset' or 'joint_positions', "
                "not both."
            )

        if preset is not None:
            config = get_joint_config(preset)

            if config is None:
                raise ValueError(
                    f"Unknown joint preset: {preset}"
                )

            preset_joint_names, preset_joint_positions = config

            return self._planner.move_to_joint_positions(
                preset_joint_names,
                preset_joint_positions,
            )

        if joint_positions is not None:
            if joint_names is None:
                joint_names = (
                    self._planner.get_current_joint_names()
                )

            if not joint_names:
                raise RuntimeError(
                    "Robot joint names are unavailable."
                )

            if len(joint_names) != len(joint_positions):
                raise ValueError(
                    "Number of joint names must match "
                    "number of joint positions."
                )

            return self._planner.move_to_joint_positions(
                joint_names,
                joint_positions,
            )

        raise ValueError(
            "Either 'preset' or 'joint_positions' must be provided."
        )
