import rclpy

from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    DurabilityPolicy,
    ReliabilityPolicy,
)

from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray

from robot_skill_welding_cell.cylindrical_shell_path import (
    CylindricalShellPath,
)


class CylindricalShellPublisher(Node):

    def __init__(self):
        super().__init__("cylindrical_shell_publisher")

        self.path = CylindricalShellPath()

        qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )

        self.publisher = self.create_publisher(
            MarkerArray,
            "/v3/cylindrical_shell_path",
            qos,
        )

        self.timer = self.create_timer(
            1.0, self.publish_path
        )

        self.get_logger().info(
            "Publishing 10 layers and 370 waypoints"
        )

    def publish_path(self):

        markers = MarkerArray()

        for index, layer in enumerate(self.path.generate()):

            marker = Marker()

            marker.header.frame_id = self.path.frame_id
            marker.ns = "cylindrical_shell"
            marker.id = index

            marker.type = Marker.LINE_STRIP
            marker.action = Marker.ADD

            marker.pose.orientation.w = 1.0
            marker.scale.x = 0.0015

            ratio = index / max(self.path.num_layers - 1, 1)

            marker.color.r = float(ratio)
            marker.color.g = float(1.0 - ratio)
            marker.color.b = 0.2
            marker.color.a = 1.0

            marker.frame_locked = True

            for x, y, z in layer:
                point = Point()
                point.x = x
                point.y = y
                point.z = z
                marker.points.append(point)

            markers.markers.append(marker)

        self.publisher.publish(markers)


def main():

    rclpy.init()
    node = CylindricalShellPublisher()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
