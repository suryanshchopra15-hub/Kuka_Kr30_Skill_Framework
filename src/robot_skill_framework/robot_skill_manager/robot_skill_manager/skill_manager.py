from robot_skill_manager.skills.move_home_skill import MoveHomeSkill
from robot_skill_manager.skills.move_joint_skill import MoveJointSkill
from robot_skill_manager.skills.move_pose_skill import MovePoseSkill
from robot_skill_manager.skills.move_linear_skill import MoveLinearSkill
from robot_skill_manager.skills.rotate_table_skill import RotateTableSkill
from robot_skill_manager.skills.approach_and_inspect_skill import (
    ApproachAndInspectSkill,
)
from robot_skill_manager.skills.circular_weld_skill import (
    CircularWeldSkill,
)

from robot_skill_manager.skills.additive_manufacturing_skill import (
    AdditiveManufacturingSkill,
)

from robot_skill_welding_cell.welding_process import (
    WeldingProcess,
)

from robot_skill_primitives.motion.primitive_factory import (
    PrimitiveFactory,
)

from robot_skill_primitives.motion.skill_config import (
    get_pose_config,
    get_linear_config,
)


class SkillManager:
    """Registry and dispatcher for robot skills."""

    def __init__(self, planner):
        self._welding_process = WeldingProcess()

        self._skills = {
            "move_home": MoveHomeSkill(planner),
            "move_joint": MoveJointSkill(planner),
            "move_pose": MovePoseSkill(planner),
            "move_linear": MoveLinearSkill(planner),
            "rotate_table": RotateTableSkill(planner),
            "approach_and_inspect": ApproachAndInspectSkill(
                planner
            ),
            "additive_manufacturing": AdditiveManufacturingSkill(
                planner,
                welding_process=self._welding_process,
            ),
            "circular_weld": CircularWeldSkill(
                planner,
                welding_process=self._welding_process,
            ),
        }

        self._primitives = PrimitiveFactory(
            planner,
            welding_process=self._welding_process,
        ).create()

    def execute(
        self,
        task_name: str,
        parameters=None,
    ):
        """
        Execute a task.

        Parameters may be supplied as a dictionary. Legacy
        task names such as 'move_joint_ready' remain supported.
        """
        if not task_name:
            raise ValueError(
                "Task name must not be empty."
            )

        if parameters is None:
            parameters = {}

        if not isinstance(parameters, dict):
            raise ValueError(
                "Task parameters must be a dictionary."
            )

        if task_name == "move_home":
            return self._skills["move_home"].execute()

        if task_name == "move_joint":
            return self._skills["move_joint"].execute(
                **parameters
            )

        if task_name == "move_pose":
            return self._skills["move_pose"].execute(
                **parameters
            )

        if task_name == "move_linear":
            return self._skills["move_linear"].execute(
                **parameters
            )

        if task_name == "rotate_table":
            return self._skills["rotate_table"].execute(
                **parameters
            )

        if task_name == "approach_and_inspect":
            return self._skills[
                "approach_and_inspect"
            ].execute(
                **parameters
            )

        if task_name == "additive_manufacturing":
            return self._skills["additive_manufacturing"].execute(
                **parameters
            )

        if task_name == "circular_weld":
            return self._skills["circular_weld"].execute(
                **parameters
            )

        if task_name.startswith("move_joint"):
            preset = self._extract_joint_preset(
                task_name
            )

            return self._skills["move_joint"].execute(
                preset=preset
            )

        if task_name.startswith("move_pose"):
            preset = self._extract_pose_preset(
                task_name
            )

            pose = get_pose_config(preset)

            if pose is None:
                raise ValueError(
                    f"Unknown pose preset: {preset}"
                )

            return self._skills["move_pose"].execute(
                x=pose[0],
                y=pose[1],
                z=pose[2],
                qx=pose[3],
                qy=pose[4],
                qz=pose[5],
                qw=pose[6],
            )

        if task_name.startswith("move_linear"):
            preset = self._extract_linear_preset(
                task_name
            )

            linear_config = get_linear_config(
                preset
            )

            if linear_config is None:
                raise ValueError(
                    f"Unknown linear preset: {preset}"
                )

            return self._skills["move_linear"].execute(
                x=linear_config[0],
                y=linear_config[1],
                z=linear_config[2],
                qx=linear_config[3],
                qy=linear_config[4],
                qz=linear_config[5],
                qw=linear_config[6],
            )

        raise ValueError(
            f"Unsupported task: {task_name}"
        )

    def _extract_joint_preset(self, task_name):
        """Convert a legacy joint task name into a preset."""
        if task_name == "move_joint":
            return "home"

        suffix = task_name.replace(
            "move_joint",
            "",
            1,
        ).lstrip("_")

        if suffix == "":
            return "home"

        numeric_map = {
            "1": "home",
            "2": "ready",
            "3": "front",
            "4": "left",
            "5": "right",
            "6": "park",
        }

        return numeric_map.get(
            suffix,
            suffix,
        )

    def _extract_pose_preset(self, task_name):
        """Convert a legacy pose task name into a preset."""
        if task_name == "move_pose":
            return "pose_1"

        suffix = task_name.replace(
            "move_pose",
            "",
            1,
        ).lstrip("_")

        if suffix == "":
            return "pose_1"

        if suffix.isdigit():
            return f"pose_{suffix}"

        return suffix

    def _extract_linear_preset(self, task_name):
        """Convert a legacy linear task name into a preset."""
        if task_name == "move_linear":
            return "linear_1"

        suffix = task_name.replace(
            "move_linear",
            "",
            1,
        ).lstrip("_")

        if suffix == "":
            return "linear_1"

        if suffix.isdigit():
            return f"linear_{suffix}"

        return suffix
