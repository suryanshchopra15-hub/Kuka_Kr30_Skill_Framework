import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from trajectory_msgs.msg import JointTrajectoryPoint

from robot_skill_primitives.primitive_base import PrimitiveBase


class RotateTable(PrimitiveBase):
    """Primitive for rotary table motion."""

    def __init__(self, planner):
        super().__init__(
            planner,
            "rotate_table",
        )

    def execute(
        self,
        angle,
        duration=3.0,
    ):
        """
        Execute a rotary table motion.

        Parameters
        ----------
        angle : float
            Target rotary table position in radians.
        duration : float
            Time in seconds for the motion.

        Returns
        -------
        bool
            True when the rotary table reaches the target.

        """
        if duration <= 0.0:
            raise ValueError(
                "Duration must be greater than zero."
            )

        node = getattr(self._planner, "_node", None)

        if node is None:
            raise RuntimeError(
                "A ROS 2 node is required to execute "
                "the rotary table primitive."
            )

        action_client = ActionClient(
            node,
            FollowJointTrajectory,
            "/welding_cell/rotary_table_controller/follow_joint_trajectory",
        )

        if not action_client.wait_for_server(
            timeout_sec=5.0
        ):
            raise RuntimeError(
                "Rotary table action server is not available."
            )

        goal = FollowJointTrajectory.Goal()

        goal.trajectory.joint_names = [
            "rotary_table_joint"
        ]

        point = JointTrajectoryPoint()
        point.positions = [float(angle)]

        duration_sec = int(duration)
        duration_nanosec = int(
            (duration - duration_sec) * 1e9
        )

        point.time_from_start.sec = duration_sec
        point.time_from_start.nanosec = duration_nanosec

        goal.trajectory.points = [point]

        future = action_client.send_goal_async(goal)

        rclpy.spin_until_future_complete(
            node,
            future,
        )

        goal_handle = future.result()

        if goal_handle is None or not goal_handle.accepted:
            raise RuntimeError(
                "Rotary table goal was rejected."
            )

        result_future = goal_handle.get_result_async()

        rclpy.spin_until_future_complete(
            node,
            result_future,
        )

        result = result_future.result().result

        if (
            result.error_code
            != FollowJointTrajectory.Result.SUCCESSFUL
        ):
            raise RuntimeError(
                "Rotary table motion failed: "
                f"{result.error_string}"
            )

        return True
