from math import sqrt

from moveit_msgs.srv import GetPositionIK
from geometry_msgs.msg import PoseStamped

import rclpy


class IKSolver:

    def __init__(self, node):

        self._node = node

        self._client = node.create_client(
            GetPositionIK,
            "/compute_ik"
        )

        while not self._client.wait_for_service(timeout_sec=1.0):
            node.get_logger().info(
                "Waiting for /compute_ik..."
            )

    @staticmethod
    def _quaternion_multiply(q1, q2):
        x1, y1, z1, w1 = q1
        x2, y2, z2, w2 = q2

        return (
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        )

    @staticmethod
    def _quaternion_inverse(q):
        x, y, z, w = q

        norm_sq = (
            x * x +
            y * y +
            z * z +
            w * w
        )

        if norm_sq <= 1e-12:
            raise ValueError(
                "Cannot invert a zero-length quaternion."
            )

        return (
            -x / norm_sq,
            -y / norm_sq,
            -z / norm_sq,
            w / norm_sq,
        )

    @staticmethod
    def _rotate_vector(q, vector):
        q_vec = (
            vector[0],
            vector[1],
            vector[2],
            0.0,
        )

        rotated = IKSolver._quaternion_multiply(
            IKSolver._quaternion_multiply(
                q,
                q_vec,
            ),
            IKSolver._quaternion_inverse(q),
        )

        return rotated[:3]

    @classmethod
    def _tcp_pose_to_tool0_pose(
        cls,
        x,
        y,
        z,
        qx,
        qy,
        qz,
        qw,
    ):
        """
        Convert a desired TCP pose into the corresponding tool0 pose.

        URDF chain:

            tool0
              |
              +-- welding_torch
              |
              +-- tcp

        tool0 -> welding_torch:
            xyz = (0.15, 0, 0)
            rpy = (0, pi/2, 0)

        welding_torch -> tcp:
            xyz = (0, 0, 0.15)

        The resulting tool0 -> tcp transform is represented here
        as a 0.30 m translation along tool0 X and a Ry(pi/2)
        rotation.
        """

        tcp_q = (
            qx,
            qy,
            qz,
            qw,
        )

        tool0_to_tcp_q = (
            0.0,
            sqrt(0.5),
            0.0,
            sqrt(0.5),
        )

        tool0_q = cls._quaternion_multiply(
            tcp_q,
            cls._quaternion_inverse(
                tool0_to_tcp_q
            ),
        )

        offset_in_base = cls._rotate_vector(
            tool0_q,
            (0.30, 0.0, 0.0),
        )

        tool0_x = x - offset_in_base[0]
        tool0_y = y - offset_in_base[1]
        tool0_z = z - offset_in_base[2]

        return (
            tool0_x,
            tool0_y,
            tool0_z,
            tool0_q[0],
            tool0_q[1],
            tool0_q[2],
            tool0_q[3],
        )


    def compute_ik(
        self,
        x,
        y,
        z,
        qx,
        qy,
        qz,
        qw,
        target_link="tool0",
        seed_joint_names=None,
        seed_joint_positions=None,
    ):

        if target_link == "tcp":

            (
                x,
                y,
                z,
                qx,
                qy,
                qz,
                qw,
            ) = self._tcp_pose_to_tool0_pose(
                x,
                y,
                z,
                qx,
                qy,
                qz,
                qw,
            )

        elif target_link != "tool0":

            raise ValueError(
                f"Unsupported target_link: {target_link}"
            )

        req = GetPositionIK.Request()

        req.ik_request.group_name = "manipulator"

        # MoveIt is configured to solve IK for tool0.
        req.ik_request.ik_link_name = "tool0"

        # Use the current robot state as the IK seed when supplied.
        if (
            seed_joint_names is not None
            and seed_joint_positions is not None
        ):
            req.ik_request.robot_state.joint_state.name = list(
                seed_joint_names
            )

            req.ik_request.robot_state.joint_state.position = list(
                seed_joint_positions
            )

        pose = PoseStamped()

        pose.header.frame_id = "base_link"

        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = z

        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw

        req.ik_request.pose_stamped = pose

        req.ik_request.timeout.sec = 5

        req.ik_request.avoid_collisions = False

        future = self._client.call_async(req)

        rclpy.spin_until_future_complete(
            self._node,
            future
        )

        result = future.result()

        if result.error_code.val != 1:

            self._node.get_logger().error(
                "No IK solution found."
            )

            return None

        return (
            result.solution.joint_state.name,
            result.solution.joint_state.position
        )