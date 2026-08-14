from abc import ABC, abstractmethod


class PrimitiveBase(ABC):
    """Base class for all robot primitives."""

    def __init__(self, planner, name):
        self._planner = planner
        self._name = name

    @property
    def name(self):
        """Return the primitive name."""
        return self._name

    @abstractmethod
    def execute(self, *args, **kwargs):
        """Execute the primitive."""
        raise NotImplementedError
