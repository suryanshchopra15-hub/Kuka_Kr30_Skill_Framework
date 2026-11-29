from abc import ABC, abstractmethod

from robot_skill_welding_cell.welding_state import WeldingState


class WeldingProcessInterface(ABC):
    """Interface for controlling a welding process."""

    @property
    @abstractmethod
    def state(self) -> WeldingState:
        """Return the current welding-process state."""
        raise NotImplementedError

    @abstractmethod
    def welding_on(self) -> bool:
        """Start the welding process."""
        raise NotImplementedError

    @abstractmethod
    def welding_off(self) -> bool:
        """Stop the welding process."""
        raise NotImplementedError

    @abstractmethod
    def fault(self) -> None:
        """Put the welding process into FAULT."""
        raise NotImplementedError

    @abstractmethod
    def reset(self) -> bool:
        """Reset the process from FAULT to OFF."""
        raise NotImplementedError
