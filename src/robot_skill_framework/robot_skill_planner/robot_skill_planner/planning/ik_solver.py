from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

from moveit_msgs.srv import GetPositionIK
from geometry_msgs.msg import PoseStamped

import rclpy


class IKSolver:

    def __init__(self, node):

        self._node = node

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(
            self._tf_buffer,
            node,
            spin_thread=False,
        )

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

    def _get_tool0_to_tcp(self):
        """Read the actual tool transformation from TF."""

        stamp = Time()

        if not self._tf_buffer.can_transform(
            "tool0", "tcp", stamp
        ):
            future = self._tf_buffer.wait_for_transform_async(
                "tool0", "tcp", stamp
            )

            if not future.done():
                rclpy.spin_until_future_complete(
                    self._node,
                    future,
                    timeout_sec=5.0,
                )

            if not future.done():
                future.cancel()
                raise RuntimeError(
                    "tool0 -> tcp transform unavailable."
                )

        transform = self._tf_buffer.lookup_transform(
            "tool0", "tcp", stamp
        ).transform

        p = transform.translation
        q = transform.rotation

        return (
            (p.x, p.y, p.z),
            (q.x, q.y, q.z, q.w),
        )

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
        tool_offset,
        tool_rotation,
    ):
        """Convert desired TCP pose using the model-derived transform."""

        tcp_q = (qx, qy, qz, qw)

        tool0_q = cls._quaternion_multiply(
            tcp_q,
            cls._quaternion_inverse(tool_rotation),
        )

        offset_in_base = cls._rotate_vector(
            tool0_q,
            tool_offset,
        )

        return (
            x - offset_in_base[0],
            y - offset_in_base[1],
            z - offset_in_base[2],
            *tool0_q,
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

            tool_offset, tool_rotation = self._get_tool0_to_tcp()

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
                tool_offset,
                tool_rotation,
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