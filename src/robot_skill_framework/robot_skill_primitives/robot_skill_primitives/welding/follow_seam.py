from robot_skill_primitives.primitive_base import PrimitiveBase
from robot_skill_welding_cell.synchronized_trajectory import (
    SynchronizedTrajectory,
)
from robot_skill_welding_cell.synchronized_trajectory_executor import (
    SynchronizedTrajectoryExecutor,
)


class FollowSeam(PrimitiveBase):
    """Primitive for executing a synchronized welding seam trajectory."""

    def __init__(self, planner):
        super().__init__(planner, "follow_seam")

        node = getattr(planner, "_node", None)

        if node is None:
            raise RuntimeError(
                "A ROS 2 node is required to execute the seam."
            )

        self._executor = SynchronizedTrajectoryExecutor(node)

    def execute(self, trajectory):
        """Execute a synchronized robot and rotary-table seam trajectory."""
        if not isinstance(
            trajectory,
            SynchronizedTrajectory,
        ):
            raise TypeError(
                "trajectory must be a SynchronizedTrajectory."
            )

        return self._executor.execute(trajectory)
