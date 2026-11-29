import rclpy
from rclpy.duration import Duration

from action_msgs.msg import GoalStatus

from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient

from trajectory_msgs.msg import JointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint

from robot_skill_welding_cell.synchronized_trajectory import (
    SynchronizedTrajectory,
)


class SynchronizedTrajectoryExecutor:
    """Execute robot and rotary-table trajectories concurrently."""

    ROBOT_ACTION = "/joint_trajectory_controller/follow_joint_trajectory"
    TABLE_ACTION = (
        "/welding_cell/rotary_table_controller/"
        "follow_joint_trajectory"
    )

    def __init__(self, node):
        self._node = node

        self._robot_client = ActionClient(
            self._node,
            FollowJointTrajectory,
            self.ROBOT_ACTION,
        )

        self._table_client = ActionClient(
            self._node,
            FollowJointTrajectory,
            self.TABLE_ACTION,
        )

    def _wait_for_action_servers(self):
        """Wait for both trajectory action servers."""
        if not self._robot_client.wait_for_server(
            timeout_sec=5.0
        ):
            self._node.get_logger().error(
                "Robot trajectory action server is not available."
            )
            return False

        if not self._table_client.wait_for_server(
            timeout_sec=5.0
        ):
            self._node.get_logger().error(
                "Rotary table trajectory action server is not available."
            )
            return False

        return True

    @staticmethod
    def _duration_to_msg(duration):
        """Convert seconds to a ROS 2 Duration message."""
        point_duration = JointTrajectoryPoint()

        seconds = int(duration)
        nanoseconds = int(
            (duration - seconds) * 1e9
        )

        point_duration.time_from_start.sec = seconds
        point_duration.time_from_start.nanosec = nanoseconds

        return point_duration.time_from_start

    def _build_robot_trajectory(
        self,
        trajectory: SynchronizedTrajectory,
    ):
        """Build the robot JointTrajectory message."""
        result = JointTrajectory()
        result.joint_names = list(
            trajectory.robot_joint_names
        )

        for point in trajectory.points:
            ros_point = JointTrajectoryPoint()

            ros_point.positions = list(
                point.robot_positions
            )

            ros_point.time_from_start = (
                self._duration_to_msg(
                    point.time_from_start
                )
            )

            result.points.append(ros_point)

        return result

    def _build_table_trajectory(
        self,
        trajectory: SynchronizedTrajectory,
    ):
        """Build the rotary-table JointTrajectory message."""
        result = JointTrajectory()
        result.joint_names = [
            trajectory.table_joint_name
        ]

        for point in trajectory.points:
            ros_point = JointTrajectoryPoint()

            ros_point.positions = [
                point.table_position
            ]

            ros_point.time_from_start = (
                self._duration_to_msg(
                    point.time_from_start
                )
            )

            result.points.append(ros_point)

        return result

    def _cancel_goal(self, goal_handle, label):
        """Cancel an active trajectory goal and wait for the response."""
        if goal_handle is None or not goal_handle.accepted:
            return True

        cancel_future = goal_handle.cancel_goal_async()

        while not cancel_future.done():
            self._skill_spin_once(
                self._node,
                timeout_sec=0.1,
            )

        cancel_response = cancel_future.result()

        if cancel_response is None:
            self._node.get_logger().error(
                f"No cancellation response received for {label} trajectory."
            )
            return False

        if not cancel_response.goals_canceling:
            self._node.get_logger().error(
                f"Failed to cancel {label} trajectory."
            )
            return False

        self._node.get_logger().warn(
            f"Cancelled active {label} trajectory after synchronized failure."
        )
        return True

    def execute(self, trajectory):
        """Send both trajectories concurrently and await both results."""
        if not isinstance(
            trajectory,
            SynchronizedTrajectory,
        ):
            raise TypeError(
                "trajectory must be a SynchronizedTrajectory."
            )

        if not self._wait_for_action_servers():
            return False

        robot_trajectory = self._build_robot_trajectory(
            trajectory
        )

        table_trajectory = self._build_table_trajectory(
            trajectory
        )

        now = self._node.get_clock().now()

        if now.nanoseconds == 0:
            self._node.get_logger().error(
                "ROS clock is not initialized."
            )
            return False

        start_stamp = (
            now + Duration(seconds=2.0)
        ).to_msg()

        robot_trajectory.header.stamp = start_stamp
        table_trajectory.header.stamp = start_stamp

        self._node.get_logger().info(
            f"Common trajectory start: "
            f"{start_stamp.sec}.{start_stamp.nanosec:09d}"
        )

        robot_goal = FollowJointTrajectory.Goal()
        robot_goal.trajectory = robot_trajectory

        table_goal = FollowJointTrajectory.Goal()
        table_goal.trajectory = table_trajectory

        self._node.get_logger().info(
            "Sending synchronized robot and rotary-table "
            f"trajectories with {len(trajectory.points)} points."
        )

        robot_future = self._robot_client.send_goal_async(
            robot_goal
        )

        table_future = self._table_client.send_goal_async(
            table_goal
        )

        while not robot_future.done() or not table_future.done():
            self._skill_spin_once(
                self._node,
                timeout_sec=0.1,
            )

        robot_handle = robot_future.result()
        table_handle = table_future.result()

        if robot_handle is None or not robot_handle.accepted:
            self._node.get_logger().error(
                "Robot trajectory goal was rejected."
            )

            if table_handle is not None and table_handle.accepted:
                self._cancel_goal(
                    table_handle,
                    "rotary-table",
                )

            return False

        if table_handle is None or not table_handle.accepted:
            self._node.get_logger().error(
                "Rotary-table trajectory goal was rejected."
            )

            self._cancel_goal(
                robot_handle,
                "robot",
            )

            return False

        self._node.get_logger().info(
            "Both synchronized robot and rotary-table goals were accepted."
        )

        robot_result_future = robot_handle.get_result_async()
        table_result_future = table_handle.get_result_async()

        robot_result = None
        table_result = None

        while robot_result is None or table_result is None:
            self._skill_spin_once(
                self._node,
                timeout_sec=0.1,
            )

            if robot_result is None and robot_result_future.done():
                robot_result = robot_result_future.result()

                if robot_result is None:
                    self._node.get_logger().error(
                        "No robot trajectory result received."
                    )

                    if not table_result_future.done():
                        self._cancel_goal(
                            table_handle,
                            "rotary-table",
                        )

                    return False

                robot_error = robot_result.result.error_code

                if (
                    robot_result.status != GoalStatus.STATUS_SUCCEEDED
                    or robot_error != FollowJointTrajectory.Result.SUCCESSFUL
                ):
                    self._node.get_logger().error(
                        "Robot trajectory failed. "
                        f"Error code: {robot_error}"
                    )

                    if not table_result_future.done():
                        self._cancel_goal(
                            table_handle,
                            "rotary-table",
                        )

                    return False

            if table_result is None and table_result_future.done():
                table_result = table_result_future.result()

                if table_result is None:
                    self._node.get_logger().error(
                        "No rotary-table trajectory result received."
                    )

                    if not robot_result_future.done():
                        self._cancel_goal(
                            robot_handle,
                            "robot",
                        )

                    return False

                table_error = table_result.result.error_code

                if (
                    table_result.status != GoalStatus.STATUS_SUCCEEDED
                    or table_error != FollowJointTrajectory.Result.SUCCESSFUL
                ):
                    self._node.get_logger().error(
                        "Rotary-table trajectory failed. "
                        f"Error code: {table_error}"
                    )

                    if not robot_result_future.done():
                        self._cancel_goal(
                            robot_handle,
                            "robot",
                        )

                    return False

        self._node.get_logger().info(
            "Synchronized robot and rotary-table execution "
            "completed successfully."
        )

        return True

    def set_callback_executor(self, executor):
        """Use an explicitly owned executor for the isolated skill node."""
        self._skill_callback_executor = executor

    def _skill_spin_once(self, node, *args, **kwargs):
        executor = getattr(self, "_skill_callback_executor", None)
        if executor is None:
            return rclpy.spin_once(node, *args, **kwargs)
        return executor.spin_once(*args, **kwargs)

    def _skill_spin_until_future_complete(self, node, *args, **kwargs):
        executor = getattr(self, "_skill_callback_executor", None)
        if executor is None:
            return rclpy.spin_until_future_complete(node, *args, **kwargs)
        return executor.spin_until_future_complete(*args, **kwargs)
