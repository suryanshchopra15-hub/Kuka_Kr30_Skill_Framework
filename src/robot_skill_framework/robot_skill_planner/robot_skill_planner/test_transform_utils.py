import rclpy
from geometry_msgs.msg import PoseStamped

from robot_skill_planner.planning.transform_utils import TransformUtils


def main():
    rclpy.init()

    node = rclpy.create_node("transform_utils_test")
    transforms = TransformUtils(node)

    pose = PoseStamped()
    pose.header.frame_id = "weld_seam"
    pose.pose.position.x = 0.0
    pose.pose.position.y = 0.0
    pose.pose.position.z = 0.0
    pose.pose.orientation.w = 1.0

    try:
        for _ in range(50):
            rclpy.spin_once(node, timeout_sec=0.1)

            if transforms._buffer.can_transform(
                "base_link",
                "weld_seam",
                rclpy.time.Time(),
            ):
                break
        else:
            raise RuntimeError(
                "TF transform from weld_seam to base_link "
                "was not available."
            )

        transformed = transforms.transform_pose(
            pose,
            "base_link",
            timeout_sec=1.0,
        )

        node.get_logger().info(
            f"Transformed pose: "
            f"x={transformed.pose.position.x:.3f}, "
            f"y={transformed.pose.position.y:.3f}, "
            f"z={transformed.pose.position.z:.3f}"
        )
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
