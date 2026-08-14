import time

from robot_skill_primitives.primitive_base import PrimitiveBase


class Wait(PrimitiveBase):
    """Primitive that pauses execution for a duration."""

    def __init__(self, planner):
        super().__init__(
            planner,
            "wait",
        )

    def execute(self, duration):
        """Wait for a specified duration in seconds."""
        if duration < 0.0:
            raise ValueError(
                "Wait duration must be non-negative."
            )

        node = getattr(
            self._planner,
            "_node",
            None,
        )

        if node is not None:
            node.get_logger().info(
                f"Waiting for {duration:.3f} seconds."
            )

        time.sleep(duration)

        return True
