from dataclasses import dataclass
from typing import List, Tuple


@dataclass(frozen=True)
class SynchronizedTrajectoryPoint:
    """Robot and rotary-table positions at one common timestamp."""

    time_from_start: float
    robot_positions: Tuple[float, ...]
    table_position: float


@dataclass(frozen=True)
class SynchronizedTrajectory:
    """Robot and rotary-table trajectories sharing one time base."""

    robot_joint_names: Tuple[str, ...]
    table_joint_name: str
    points: List[SynchronizedTrajectoryPoint]

    def __post_init__(self):
        if not self.robot_joint_names:
            raise ValueError(
                "robot_joint_names must not be empty."
            )

        if not self.table_joint_name:
            raise ValueError(
                "table_joint_name must not be empty."
            )

        if not self.points:
            raise ValueError(
                "points must not be empty."
            )

        previous_time = -1.0

        for point in self.points:
            if point.time_from_start < 0.0:
                raise ValueError(
                    "time_from_start must not be negative."
                )

            if point.time_from_start <= previous_time:
                raise ValueError(
                    "Trajectory timestamps must be strictly increasing."
                )

            if len(point.robot_positions) != len(
                self.robot_joint_names
            ):
                raise ValueError(
                    "Robot position count does not match "
                    "robot joint count."
                )

            previous_time = point.time_from_start
