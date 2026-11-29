import rclpy

from geometry_msgs.msg import PoseStamped
from tf2_ros import Buffer, TransformException, TransformListener


class TransformUtils:
    """TF2 helpers for transforming Cartesian poses between frames."""

    def __init__(self, node):
        self._node = node
        self._buffer = Buffer()
        self._listener = TransformListener(self._buffer, node)

    def transform_pose(
        self,
        pose: PoseStamped,
        target_frame: str,
        timeout_sec: float = 2.0,
    ) -> PoseStamped:
        """Transform a pose into the requested target frame."""
        try:
            transform = self._buffer.lookup_transform(
                target_frame,
                pose.header.frame_id,
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(
                    seconds=timeout_sec
                ),
            )
        except TransformException as exc:
            raise RuntimeError(
                f"Could not transform pose from "
                f"'{pose.header.frame_id}' to '{target_frame}': {exc}"
            ) from exc

        from tf2_geometry_msgs import do_transform_pose

        transformed_pose = do_transform_pose(
            pose.pose,
            transform,
        )

        result = PoseStamped()
        result.header.frame_id = target_frame
        result.header.stamp = pose.header.stamp
        result.pose = transformed_pose

        return result
