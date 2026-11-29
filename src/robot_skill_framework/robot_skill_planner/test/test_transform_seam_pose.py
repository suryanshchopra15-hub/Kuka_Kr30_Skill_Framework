import rclpy

from geometry_msgs.msg import PoseStamped

from robot_skill_planner.planning.transform_utils import TransformUtils


def main():
    rclpy.init()

    node = rclpy.create_node("test_transform_seam_pose")
    tf_utils = TransformUtils(node)

    pose = PoseStamped()
    pose.header.frame_id = "weld_seam"
    pose.pose.position.x = 0.24
    pose.pose.position.y = 0.0
    pose.pose.position.z = 0.0
    pose.pose.orientation.w = 1.0

    # Give the TF listener time to receive transforms.
    for _ in range(50):
        rclpy.spin_once(node, timeout_sec=0.1)

        try:
            transformed = tf_utils.transform_pose(
                pose,
                "base_link",
                timeout_sec=0.1,
            )

            print("TRANSFORM SUCCESS")
            print(
                f"x={transformed.pose.position.x:.6f}, "
                f"y={transformed.pose.position.y:.6f}, "
                f"z={transformed.pose.position.z:.6f}"
            )
            print(
                f"qx={transformed.pose.orientation.x:.6f}, "
                f"qy={transformed.pose.orientation.y:.6f}, "
                f"qz={transformed.pose.orientation.z:.6f}, "
                f"qw={transformed.pose.orientation.w:.6f}"
            )
            break

        except RuntimeError:
            continue
    else:
        print("TRANSFORM FAILED")

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
