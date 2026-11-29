import rclpy

from rclpy.action import ActionClient

from control_msgs.action import FollowJointTrajectory

from trajectory_msgs.msg import JointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint


class TrajectoryExecutor:
    """Execute joint trajectories through ROS 2 control."""

    def __init__(self, node):
        self._node = node

        self._action_client = ActionClient(
            self._node,
            FollowJointTrajectory,
            "/joint_trajectory_controller/"
            "follow_joint_trajectory",
        )

    def _wait_for_action_server(self):
        """Wait for the FollowJointTrajectory action server."""
        self._node.get_logger().info(
            "Waiting for FollowJointTrajectory action server..."
        )

        if not self._action_client.wait_for_server(
            timeout_sec=5.0
        ):
            self._node.get_logger().error(
                "FollowJointTrajectory action server "
                "is not available."
            )
            return False

        return True

    def execute(
        self,
        joint_names,
        joint_positions,
        duration=5,
    ):
        """Execute a single joint target."""
        if not joint_names:
            self._node.get_logger().error(
                "No joint names provided."
            )
            return False

        if not joint_positions:
            self._node.get_logger().error(
                "No joint positions provided."
            )
            return False

        if len(joint_names) != len(joint_positions):
            self._node.get_logger().error(
                "Joint name and position counts do not match."
            )
            return False

        trajectory = JointTrajectory()

        trajectory.joint_names = list(joint_names)

        point = JointTrajectoryPoint()

        point.positions = list(joint_positions)

        point.time_from_start.sec = int(duration)

        point.time_from_start.nanosec = 0

        trajectory.points.append(point)

        return self.execute_trajectory(trajectory)

    def execute_trajectory(self, trajectory):
        """Execute a complete JointTrajectory."""
        if not trajectory.joint_names:
            self._node.get_logger().error(
                "Trajectory contains no joint names."
            )
            return False

        if not trajectory.points:
            self._node.get_logger().error(
                "Trajectory contains no points."
            )
            return False

        if not self._wait_for_action_server():
            return False

        self._node.get_logger().info(
            f"Executing trajectory with "
            f"{len(trajectory.points)} points."
        )

        goal = FollowJointTrajectory.Goal()

        goal.trajectory = trajectory

        self._node.get_logger().info(
            f"Sending trajectory with "
            f"{len(trajectory.joint_names)} joints."
        )

        goal_future = self._action_client.send_goal_async(
            goal
        )

        self._skill_spin_until_future_complete(
            self._node,
            goal_future,
        )

        goal_handle = goal_future.result()

        if goal_handle is None:
            self._node.get_logger().error(
                "Failed to send trajectory goal."
            )
            return False

        if not goal_handle.accepted:
            self._node.get_logger().error(
                "Trajectory goal was rejected."
            )
            return False

        self._node.get_logger().info(
            "Trajectory goal accepted."
        )

        result_future = goal_handle.get_result_async()

        self._skill_spin_until_future_complete(
            self._node,
            result_future,
        )

        result = result_future.result()

        if result is None:
            self._node.get_logger().error(
                "No trajectory execution result received."
            )
            return False

        error_code = result.result.error_code

        if error_code != 0:
            self._node.get_logger().error(
                "Trajectory execution failed. "
                f"FollowJointTrajectory error code: "
                f"{error_code}"
            )
            return False

        self._node.get_logger().info(
            "Trajectory execution completed successfully."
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
