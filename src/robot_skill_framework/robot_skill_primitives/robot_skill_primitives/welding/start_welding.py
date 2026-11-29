from robot_skill_primitives.primitive_base import PrimitiveBase
from robot_skill_welding_cell.welding_process_interface import (
    WeldingProcessInterface,
)


class StartWelding(PrimitiveBase):
    """Primitive for starting the welding process."""

    def __init__(self, planner, welding_process):
        super().__init__(
            planner,
            "start_welding",
        )
        if not isinstance(
            welding_process,
            WeldingProcessInterface,
        ):
            raise TypeError(
                "welding_process must implement "
                "WeldingProcessInterface."
            )

        self._welding_process = welding_process

    def execute(self):
        """Start the welding process."""
        return self._welding_process.welding_on()
