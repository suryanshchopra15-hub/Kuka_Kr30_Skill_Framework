from abc import ABC, abstractmethod


class BaseSkill(ABC):
    """Base interface for all high level robot skills."""

    @abstractmethod
    def execute(self):
        """Execute the skill."""
        raise NotImplementedError
