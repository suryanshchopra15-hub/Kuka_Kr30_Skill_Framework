from robot_skill_welding_cell.welding_process_interface import (
    WeldingProcessInterface,
)
from robot_skill_welding_cell.welding_state import WeldingState


class WeldingProcess(WeldingProcessInterface):
    """Deterministic simulation implementation of the welding process."""

    def __init__(self):
        self._state = WeldingState.OFF

    @property
    def state(self) -> WeldingState:
        return self._state

    def welding_on(self) -> bool:
        """Start the welding process."""
        if self._state != WeldingState.OFF:
            return False

        self._state = WeldingState.STARTING
        self._state = WeldingState.ON
        return True

    def welding_off(self) -> bool:
        """Stop the welding process."""
        if self._state != WeldingState.ON:
            return False

        self._state = WeldingState.STOPPING
        self._state = WeldingState.OFF
        return True

    def fault(self) -> None:
        """Put the welding process into FAULT."""
        self._state = WeldingState.FAULT

    def reset(self) -> bool:
        """Reset the process from FAULT to OFF."""
        if self._state != WeldingState.FAULT:
            return False

        self._state = WeldingState.OFF
        return True
