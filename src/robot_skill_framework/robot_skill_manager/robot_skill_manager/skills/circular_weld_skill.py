import math

from geometry_msgs.msg import PoseStamped

from robot_skill_manager.skills.base_skill import BaseSkill

from robot_skill_welding_cell.circular_seam import CircularSeam
from robot_skill_welding_cell.welding_process_interface import (
    WeldingProcessInterface,
)
from robot_skill_welding_cell.coordinated_seam_trajectory import (
    CoordinatedSeamTrajectoryGenerator,
)
from robot_skill_welding_cell.synchronized_trajectory import (
    SynchronizedTrajectory,
    SynchronizedTrajectoryPoint,
)
from robot_skill_welding_cell.synchronized_trajectory_executor import (
    SynchronizedTrajectoryExecutor,
)
from robot_skill_welding_cell.welding_synchronizer import (
    WeldingSynchronizer,
)

from robot_skill_planner.planning.ik_solver import IKSolver
from robot_skill_planner.planning.transform_utils import TransformUtils


class CircularWeldSkill(BaseSkill):
    """
    Coordinated circular welding skill.

    The skill:
      1. Generates coordinated seam points and rotary-table motion.
      2. Transforms Cartesian TCP poses into base_link.
      3. Solves TCP IK sequentially using the previous solution as the seed.
      4. Builds synchronized robot and rotary-table trajectories.
      5. Starts the welding process.
      6. Executes the synchronized trajectories.
      7. Stops the welding process after execution.
    """

    def __init__(
        self,
        planner,
        welding_process: WeldingProcessInterface,
    ):
        self._planner = planner
        self._welding_process = welding_process

        self._node = planner._node
        self._robot_state = planner._robot_state

        self._ik_solver = IKSolver(self._node)
        self._tf_utils = TransformUtils(self._node)
        self._synchronized_trajectory_executor = (
            SynchronizedTrajectoryExecutor(self._node)
        )

    def execute(
        self,
        radius=0.24,
        max_angular_step=math.radians(10.0),
        frame_id="weld_seam",
        z=0.0,
        orientation=(0.0, 1.0, 0.0, 0.0),
        point_duration=2.0,
        table_motion_fraction=1.0,
        welding_enabled=True,
        plan_only=False,
        validated_plan_path=None,
    ):
        """
        Execute a circular robot trajectory.

        Parameters are expressed in the seam frame.

        radius:
            Circular seam radius in metres.

        max_angular_step:
            Maximum angular distance between consecutive seam points,
            in radians.

        frame_id:
            TF frame containing the circular seam.

        z:
            Seam height in the seam frame.

        orientation:
            Desired TCP orientation in the seam frame.

        point_duration:
            Seconds between trajectory points.

        welding_enabled:
            Enable the welding process around trajectory execution.
        """
        if validated_plan_path is not None:
            # Imported only for the validated simulation path.
            from .validated_radial_execution import run_validated_radial_motion

            try:
                return run_validated_radial_motion(
                    validated_plan_path,
                    self._welding_process,
                    plan_only=plan_only,
                    welding_enabled=welding_enabled,
                )
            except Exception as exc:
                self._node.get_logger().error(
                    f"Validated radial skill failed: {exc}"
                )
                return False

        if radius <= 0.0:
            raise ValueError(
                "radius must be greater than zero."
            )

        if max_angular_step <= 0.0:
            raise ValueError(
                "max_angular_step must be greater than zero."
            )

        if point_duration <= 0.0:
            raise ValueError(
                "point_duration must be greater than zero."
            )

        if not frame_id:
            raise ValueError(
                "frame_id must not be empty."
            )

        if not self._robot_state.has_state():
            self._node.get_logger().error(
                "Current robot joint state is unavailable."
            )
            return False

        seed_names = list(
            self._robot_state.get_joint_names()
        )
        seed_positions = list(
            self._robot_state.get_joint_positions()
        )

        seam = CircularSeam(
            frame_id=frame_id,
            radius=radius,
            start_angle=0.0,
            end_angle=2.0 * math.pi,
        )

        num_intervals = math.ceil(
            seam.angle_span / max_angular_step
        )
        num_points = num_intervals + 1

        self._node.get_logger().info(
            f"CircularWeldSkill sampling: "
            f"max_angular_step={math.degrees(max_angular_step):.2f} deg, "
            f"num_points={num_points}"
        )

        total_duration = (num_points - 1) * point_duration
        welding_speed = (2.0 * math.pi * radius) / total_duration

        synchronizer = WeldingSynchronizer(
            seam_radius=radius,
            welding_speed=welding_speed,
            table_motion_fraction=table_motion_fraction,
        )

        generator = CoordinatedSeamTrajectoryGenerator(
            seam=seam,
            synchronizer=synchronizer,
            center_x=1.60,
            center_y=0.0,
            seam_z=0.92 + z,
            orientation=orientation,
        )

        seam_points = generator.generate(
            num_points=num_points,
        )

        synchronized_points = []
        joint_order = None

        for index, seam_point in enumerate(
            seam_points
        ):
            pose = PoseStamped()

            pose.header.frame_id = seam_point.frame_id

            pose.pose.position.x = seam_point.x
            pose.pose.position.y = seam_point.y
            pose.pose.position.z = seam_point.z

            pose.pose.orientation.x = seam_point.qx
            pose.pose.orientation.y = seam_point.qy
            pose.pose.orientation.z = seam_point.qz
            pose.pose.orientation.w = seam_point.qw

            try:
                transformed = (
                    self._tf_utils.transform_pose(
                        pose,
                        "base_link",
                        timeout_sec=2.0,
                    )
                )
            except RuntimeError as exc:
                self._node.get_logger().error(
                    f"Failed to transform seam point "
                    f"{index + 1}: {exc}"
                )
                return False

            result = self._ik_solver.compute_ik(
                transformed.pose.position.x,
                transformed.pose.position.y,
                transformed.pose.position.z,
                transformed.pose.orientation.x,
                transformed.pose.orientation.y,
                transformed.pose.orientation.z,
                transformed.pose.orientation.w,
                target_link="tcp",
                seed_joint_names=seed_names,
                seed_joint_positions=seed_positions,
            )

            if result is None:
                self._node.get_logger().error(
                    f"IK failed for seam point "
                    f"{index + 1}/{num_points}."
                )
                return False

            result_names, result_positions = result

            if joint_order is None:
                joint_order = tuple(result_names)

            position_by_name = dict(
                zip(
                    result_names,
                    result_positions,
                )
            )

            robot_positions = tuple(
                position_by_name[name]
                for name in joint_order
            )

            synchronized_points.append(
                SynchronizedTrajectoryPoint(
                    time_from_start=seam_point.time_from_start,
                    robot_positions=robot_positions,
                    table_position=seam_point.table_angle,
                )
            )

            seed_names = list(result_names)
            seed_positions = list(result_positions)

        synchronized_trajectory = SynchronizedTrajectory(
            robot_joint_names=joint_order,
            table_joint_name="rotary_table_joint",
            points=synchronized_points,
        )

        self._node.get_logger().info(
            f"CircularWeldSkill generated "
            f"{len(synchronized_trajectory.points)} "
            "synchronized trajectory points."
        )

        if plan_only:
            points = synchronized_trajectory.points

            self._node.get_logger().info(
                f"PLAN ONLY: {len(points)} IK solutions generated."
            )

            self._node.get_logger().info(
                f"Joint order: {joint_order}"
            )

            self._node.get_logger().info(
                f"First robot position: {points[0].robot_positions}"
            )

            self._node.get_logger().info(
                f"Final robot position: {points[-1].robot_positions}"
            )

            max_joint_step = max(
                abs(b - a)
                for previous, current in zip(points, points[1:])
                for a, b in zip(
                    previous.robot_positions,
                    current.robot_positions,
                )
            )

            self._node.get_logger().info(
                f"Maximum adjacent joint step: {max_joint_step:.6f} rad"
            )

            for joint_index, joint_name in enumerate(joint_order):
                steps = [
                    abs(
                        current.robot_positions[joint_index]
                        - previous.robot_positions[joint_index]
                    )
                    for previous, current in zip(points, points[1:])
                ]

                max_step = max(steps)
                segment = steps.index(max_step)

                self._node.get_logger().info(
                    f"{joint_name}: "
                    f"max_step={max_step:.6f} rad, "
                    f"segment={segment + 1}->{segment + 2}"
                )

            self._node.get_logger().info(
                f"Table start: {points[0].table_position:.6f} rad"
            )

            self._node.get_logger().info(
                f"Table end: {points[-1].table_position:.6f} rad"
            )

            self._node.get_logger().info(
                f"Duration: {points[-1].time_from_start:.2f} seconds"
            )

            self._node.get_logger().info(
                "Planning completed without motion or welding."
            )

            return True

        if welding_enabled:
            if not self._welding_process.welding_on():
                self._node.get_logger().error(
                    "Failed to start welding process."
                )
                return False

            self._node.get_logger().info(
                "Welding process started."
            )
        else:
            self._node.get_logger().info(
                "Welding process disabled for motion-only execution."
            )

        execution_exception = False

        try:
            execution_success = (
                self._synchronized_trajectory_executor.execute(
                    synchronized_trajectory
                )
            )
        except Exception as exc:
            self._node.get_logger().error(
                "Synchronized robot and rotary-table "
                f"trajectory execution raised an exception: {exc}"
            )
            if welding_enabled:
                self._welding_process.fault()
                self._node.get_logger().error(
                    "Welding process entered FAULT state."
                )
            execution_success = False
            execution_exception = True

        if not execution_success and not execution_exception:
            if welding_enabled:
                self._welding_process.fault()
                self._node.get_logger().error(
                    "Welding process entered FAULT state after "
                    "trajectory execution failure."
                )
            else:
                self._node.get_logger().error(
                    "Synchronized motion execution failed."
                )

        if welding_enabled:
            if not self._welding_process.welding_off():
                self._node.get_logger().error(
                    "Failed to stop welding process."
                )
                return False

            self._node.get_logger().info(
                "Welding process stopped."
            )

        return execution_success
