from action_msgs.msg import GoalStatus
from rclpy.time import Time

from control_msgs.action import FollowJointTrajectory

from robot_skill_welding_cell.synchronized_trajectory import (
    SynchronizedTrajectory,
    SynchronizedTrajectoryPoint,
)
from robot_skill_welding_cell.synchronized_trajectory_executor import (
    SynchronizedTrajectoryExecutor,
)


def make_trajectory():
    return SynchronizedTrajectory(
        robot_joint_names=(
            "joint_1",
            "joint_2",
            "joint_3",
            "joint_4",
            "joint_5",
            "joint_6",
        ),
        table_joint_name="rotary_table_joint",
        points=[
            SynchronizedTrajectoryPoint(
                time_from_start=0.0,
                robot_positions=(0.0, 0.1, 0.2, 0.3, 0.4, 0.5),
                table_position=0.0,
            ),
            SynchronizedTrajectoryPoint(
                time_from_start=2.5,
                robot_positions=(0.5, 0.6, 0.7, 0.8, 0.9, 1.0),
                table_position=0.25,
            ),
        ],
    )


def make_executor():
    executor = object.__new__(SynchronizedTrajectoryExecutor)
    return executor


def test_build_robot_trajectory():
    trajectory = make_trajectory()
    executor = make_executor()

    result = executor._build_robot_trajectory(
        trajectory,
    )

    assert result.joint_names == list(
        trajectory.robot_joint_names
    )

    assert len(result.points) == 2

    assert list(result.points[0].positions) == [
        0.0, 0.1, 0.2, 0.3, 0.4, 0.5
    ]

    assert result.points[1].time_from_start.sec == 2
    assert result.points[1].time_from_start.nanosec == 500000000


def test_build_table_trajectory():
    trajectory = make_trajectory()
    executor = make_executor()

    result = executor._build_table_trajectory(
        trajectory,
    )

    assert result.joint_names == [
        "rotary_table_joint"
    ]

    assert len(result.points) == 2

    assert list(result.points[1].positions) == [0.25]

    assert result.points[1].time_from_start.sec == 2
    assert result.points[1].time_from_start.nanosec == 500000000

class FakeLogger:
    def info(self, message):
        pass

    def error(self, message):
        pass

    def warn(self, message):
        pass


class FakeNode:
    def get_logger(self):
        return FakeLogger()

    def get_clock(self):
        return self

    def now(self):
        return Time(seconds=10)


class FakeFuture:
    def __init__(self, value=None, done=True):
        self._value = value
        self._done = done

    def done(self):
        return self._done

    def result(self):
        return self._value


class FakeCancelResponse:
    def __init__(self):
        self.goals_canceling = [object()]


class FakeGoalHandle:
    accepted = True

    def __init__(self, result=None, result_done=True):
        self._result_future = FakeFuture(
            result,
            done=result_done,
        )
        self.cancel_called = False

    def get_result_async(self):
        return self._result_future

    def cancel_goal_async(self):
        self.cancel_called = True
        return FakeFuture(FakeCancelResponse())


class FakeActionClient:
    def __init__(self, goal_handle):
        self.goal_handle = goal_handle

    def send_goal_async(self, goal):
        self.last_goal = goal
        return FakeFuture(self.goal_handle)


class FakeActionResult:
    def __init__(
        self,
        error_code,
        status=GoalStatus.STATUS_ABORTED,
    ):
        self.status = status
        self.result = type(
            "Result",
            (),
            {"error_code": error_code},
        )()


def make_failure_executor(robot_handle, table_handle):
    executor = make_executor()
    executor._node = FakeNode()
    executor._robot_client = FakeActionClient(robot_handle)
    executor._table_client = FakeActionClient(table_handle)
    executor._wait_for_action_servers = lambda: True
    return executor


def test_robot_failure_cancels_active_table(monkeypatch):
    robot_handle = FakeGoalHandle(
        FakeActionResult(
            FollowJointTrajectory.Result.INVALID_GOAL
        )
    )
    table_handle = FakeGoalHandle(
        None,
        result_done=False,
    )

    executor = make_failure_executor(
        robot_handle,
        table_handle,
    )

    monkeypatch.setattr(
        "robot_skill_welding_cell.synchronized_trajectory_executor.rclpy.spin_once",
        lambda node, timeout_sec: None,
    )

    result = executor.execute(make_trajectory())

    assert result is False
    assert table_handle.cancel_called is True


def test_table_failure_cancels_active_robot(monkeypatch):
    robot_handle = FakeGoalHandle(
        None,
        result_done=False,
    )
    table_handle = FakeGoalHandle(
        FakeActionResult(
            FollowJointTrajectory.Result.INVALID_GOAL
        )
    )

    executor = make_failure_executor(
        robot_handle,
        table_handle,
    )

    monkeypatch.setattr(
        "robot_skill_welding_cell.synchronized_trajectory_executor.rclpy.spin_once",
        lambda node, timeout_sec: None,
    )

    result = executor.execute(make_trajectory())

    assert result is False
    assert robot_handle.cancel_called is True



def test_common_start_timestamp(monkeypatch):
    robot_handle = FakeGoalHandle(
        FakeActionResult(
            FollowJointTrajectory.Result.SUCCESSFUL,
            status=GoalStatus.STATUS_SUCCEEDED,
        )
    )

    table_handle = FakeGoalHandle(
        FakeActionResult(
            FollowJointTrajectory.Result.SUCCESSFUL,
            status=GoalStatus.STATUS_SUCCEEDED,
        )
    )

    executor = make_failure_executor(
        robot_handle,
        table_handle,
    )

    monkeypatch.setattr(
        "robot_skill_welding_cell.synchronized_trajectory_executor.rclpy.spin_once",
        lambda node, timeout_sec: None,
    )

    assert executor.execute(make_trajectory()) is True

    robot_stamp = (
        executor._robot_client.last_goal.trajectory.header.stamp
    )

    table_stamp = (
        executor._table_client.last_goal.trajectory.header.stamp
    )

    assert robot_stamp.sec == 12
    assert robot_stamp.nanosec == 0
    assert table_stamp == robot_stamp
