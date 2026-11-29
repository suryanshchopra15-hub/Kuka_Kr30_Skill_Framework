import pytest
from robot_skill_welding_cell.synchronized_trajectory import (
    SynchronizedTrajectory,
    SynchronizedTrajectoryPoint,
)

JOINTS = (
    "joint_1", "joint_2", "joint_3",
    "joint_4", "joint_5", "joint_6",
)


def point(t, positions=()):
    if not positions:
        positions = (0.0,) * 6
    return SynchronizedTrajectoryPoint(
        time_from_start=t,
        robot_positions=positions,
        table_position=0.0,
    )


def trajectory(points):
    return SynchronizedTrajectory(
        robot_joint_names=JOINTS,
        table_joint_name="rotary_table_joint",
        points=points,
    )


def test_valid():
    result = trajectory([point(0.0), point(1.0), point(2.0)])
    assert len(result.points) == 3
    assert result.points[-1].time_from_start == 2.0


def test_empty_rejected():
    with pytest.raises(ValueError):
        trajectory([])


def test_non_increasing_time_rejected():
    with pytest.raises(ValueError):
        trajectory([point(0.0), point(1.0), point(1.0)])


def test_negative_time_rejected():
    with pytest.raises(ValueError):
        trajectory([point(-0.1)])


def test_wrong_robot_position_count_rejected():
    bad = SynchronizedTrajectoryPoint(
        time_from_start=0.0,
        robot_positions=(0.0, 0.0, 0.0),
        table_position=0.0,
    )
    with pytest.raises(ValueError):
        trajectory([bad])
