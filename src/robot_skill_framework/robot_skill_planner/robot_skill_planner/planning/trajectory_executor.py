import rclpy

from rclpy.action import ActionClient

from control_msgs.action import FollowJointTrajectory

from trajectory_msgs.msg import JointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint

from builtin_interfaces.msg import Duration


class TrajectoryExecutor:

    def __init__(self, node):

        self._node = node

        self._client = ActionClient(
            node,
            FollowJointTrajectory,
            "/joint_trajectory_controller/follow_joint_trajectory"
        )

    def execute(
        self,
        joint_names,
        joint_positions,
        duration=5
    ):

        self._node.get_logger().info(
            "Waiting for trajectory controller..."
        )

        self._client.wait_for_server()

        goal_msg = FollowJointTrajectory.Goal()

        trajectory = JointTrajectory()

        trajectory.joint_names = list(joint_names)

        point = JointTrajectoryPoint()

        point.positions = list(joint_positions)

        point.time_from_start = Duration(
            sec=duration,
            nanosec=0
        )

        trajectory.points.append(point)

        goal_msg.trajectory = trajectory

        self._node.get_logger().info(
            "Sending trajectory..."
        )

        send_goal_future = self._client.send_goal_async(
            goal_msg
        )

        rclpy.spin_until_future_complete(
            self._node,
            send_goal_future
        )

        goal_handle = send_goal_future.result()

        if not goal_handle.accepted:

            self._node.get_logger().error(
                "Trajectory rejected."
            )

            return False

        self._node.get_logger().info(
            "Trajectory accepted."
        )

        result_future = goal_handle.get_result_async()

        rclpy.spin_until_future_complete(
            self._node,
            result_future
        )

        result = result_future.result().result

        if result.error_code == FollowJointTrajectory.Result.SUCCESSFUL:

            self._node.get_logger().info(
                "Trajectory execution completed."
            )

            return True

        self._node.get_logger().error(
            f"Trajectory execution failed: {result.error_string}"
        )

        return False
