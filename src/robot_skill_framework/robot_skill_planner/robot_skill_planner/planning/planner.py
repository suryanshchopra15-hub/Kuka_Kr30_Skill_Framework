import rclpy

from moveit_msgs.msg import Constraints
from moveit_msgs.msg import OrientationConstraint
from moveit_msgs.msg import PositionConstraint
from moveit_msgs.srv import GetMotionPlan
from shape_msgs.msg import SolidPrimitive

from robot_skill_planner.planning.ik_solver import IKSolver
from robot_skill_planner.planning.robot_state import RobotState
from robot_skill_planner.planning.trajectory_executor import (
    TrajectoryExecutor,
)


class Planner:
    """High level motion planning interface."""

    def __init__(self, node):
        self._node = node

        self._robot_state = RobotState(node)

        self._ik_solver = IKSolver(node)

        self._trajectory_executor = TrajectoryExecutor(node)

        self._motion_plan_client = node.create_client(
            GetMotionPlan,
            "/plan_kinematic_path",
        )

        while not self._motion_plan_client.wait_for_service(
            timeout_sec=1.0
        ):
            node.get_logger().info(
                "Waiting for /plan_kinematic_path..."
            )

    def move_to_pose(
        self,
        x,
        y,
        z,
        qx,
        qy,
        qz,
        qw,
        target_link="tool0",
    ):
        """Move to a Cartesian pose using MoveIt IK."""

        seed_joint_names = None
        seed_joint_positions = None

        if self._robot_state.has_state():
            (
                seed_joint_names,
                seed_joint_positions,
            ) = self._robot_state.get_joint_state()

        result = self._ik_solver.compute_ik(
            x,
            y,
            z,
            qx,
            qy,
            qz,
            qw,
            target_link=target_link,
            seed_joint_names=seed_joint_names,
            seed_joint_positions=seed_joint_positions,
        )

        if result is None:
            self._node.get_logger().error(
                "IK computation failed."
            )
            return False

        joint_names, joint_positions = result

        return self._trajectory_executor.execute(
            joint_names,
            joint_positions,
        )

    def move_to_joint_positions(
        self,
        joint_names,
        joint_positions,
    ):
        """Move directly to joint positions."""
        return self._trajectory_executor.execute(
            joint_names,
            joint_positions,
        )

    def move_linear(
        self,
        x,
        y,
        z,
        qx,
        qy,
        qz,
        qw,
        velocity_scaling=1.0,
        acceleration_scaling=1.0,
    ):
        """Plan and execute linear Cartesian motion using Pilz LIN."""
        if not 0.0 < velocity_scaling <= 1.0:
            raise ValueError(
                "velocity_scaling must be in the range (0, 1]."
            )

        if not 0.0 < acceleration_scaling <= 1.0:
            raise ValueError(
                "acceleration_scaling must be in the range (0, 1]."
            )

        joint_names = self._robot_state.get_joint_names()
        joint_positions = self._robot_state.get_joint_positions()

        if not joint_names or not joint_positions:
            self._node.get_logger().error(
                "Current robot joint state is unavailable."
            )
            return False

        request = GetMotionPlan.Request()

        motion_request = request.motion_plan_request

        motion_request.group_name = "manipulator"

        motion_request.pipeline_id = (
            "pilz_industrial_motion_planner"
        )

        motion_request.planner_id = "LIN"

        motion_request.num_planning_attempts = 1

        motion_request.allowed_planning_time = 5.0

        motion_request.max_velocity_scaling_factor = (
            velocity_scaling
        )

        motion_request.max_acceleration_scaling_factor = (
            acceleration_scaling
        )

        motion_request.start_state.joint_state.name = list(
            joint_names
        )

        motion_request.start_state.joint_state.position = list(
            joint_positions
        )

        motion_request.start_state.joint_state.velocity = [
            0.0
        ] * len(joint_names)

        goal = Constraints()

        position_constraint = PositionConstraint()

        position_constraint.header.frame_id = "base_link"

        position_constraint.link_name = "tool0"

        position_constraint.target_point_offset.x = 0.0
        position_constraint.target_point_offset.y = 0.0
        position_constraint.target_point_offset.z = 0.0

        sphere = SolidPrimitive()

        sphere.type = SolidPrimitive.SPHERE

        sphere.dimensions = [0.001]

        position_constraint.constraint_region.primitives.append(
            sphere
        )

        from geometry_msgs.msg import Pose

        position_pose = Pose()

        position_pose.position.x = x
        position_pose.position.y = y
        position_pose.position.z = z

        position_pose.orientation.w = 1.0

        position_constraint.constraint_region.primitive_poses.append(
            position_pose
        )

        position_constraint.weight = 1.0

        orientation_constraint = OrientationConstraint()

        orientation_constraint.header.frame_id = "base_link"

        orientation_constraint.link_name = "tool0"

        orientation_constraint.orientation.x = qx
        orientation_constraint.orientation.y = qy
        orientation_constraint.orientation.z = qz
        orientation_constraint.orientation.w = qw

        orientation_constraint.absolute_x_axis_tolerance = 0.01
        orientation_constraint.absolute_y_axis_tolerance = 0.01
        orientation_constraint.absolute_z_axis_tolerance = 0.01

        orientation_constraint.parameterization = (
            OrientationConstraint.ROTATION_VECTOR
        )

        orientation_constraint.weight = 1.0

        goal.position_constraints.append(
            position_constraint
        )

        goal.orientation_constraints.append(
            orientation_constraint
        )

        motion_request.goal_constraints.append(goal)

        self._node.get_logger().info(
            "Planning linear Cartesian motion using Pilz LIN."
        )

        future = self._motion_plan_client.call_async(
            request
        )

        rclpy.spin_until_future_complete(
            self._node,
            future,
        )

        response = future.result()

        if response is None:
            self._node.get_logger().error(
                "No response received from MoveIt."
            )
            return False

        error_code = (
            response.motion_plan_response.error_code.val
        )

        if error_code != 1:
            self._node.get_logger().error(
                f"Pilz LIN planning failed. "
                f"MoveIt error code: {error_code}"
            )
            return False

        trajectory = (
            response.motion_plan_response.trajectory.joint_trajectory
        )

        if not trajectory.points:
            self._node.get_logger().error(
                "Pilz LIN returned an empty trajectory."
            )
            return False

        self._node.get_logger().info(
            f"Pilz LIN planning succeeded with "
            f"{len(trajectory.points)} trajectory points."
        )

        return self._trajectory_executor.execute_trajectory(
            trajectory
        )

    def get_current_joint_state(self):
        """Return the current joint state."""
        return self._robot_state.get_joint_state()

    def get_current_joint_names(self):
        """Return the current joint names."""
        return self._robot_state.get_joint_names()

    def get_current_joint_positions(self):
        """Return the current joint positions."""
        return self._robot_state.get_joint_positions()

    def get_current_joint_position(self, joint_name):
        """Return the current position of one joint."""
        return self._robot_state.get_joint_position(
            joint_name
        )

    def has_robot_state(self):
        """Return whether a robot state has been received."""
        return self._robot_state.has_state()