import rclpy

from rclpy.node import Node
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject
from moveit_msgs.srv import ApplyPlanningScene
from shape_msgs.msg import SolidPrimitive

rclpy.init()
node = Node("welding_cell_collision_setup")

client = node.create_client(
    ApplyPlanningScene,
    "/apply_planning_scene",
)

try:
    if not client.wait_for_service(timeout_sec=10.0):
        raise RuntimeError("Planning scene service unavailable.")

    request = ApplyPlanningScene.Request()
    request.scene.is_diff = True
    request.scene.robot_state.is_diff = True

    objects = [
        ("cell_base", SolidPrimitive.BOX,
         [1.4, 1.4, 0.1], 0.05),

        ("rotary_table", SolidPrimitive.CYLINDER,
         [0.18, 0.45], 0.28),

        ("workpiece_fixture", SolidPrimitive.CYLINDER,
         [0.22, 0.18], 0.48),

        ("workpiece", SolidPrimitive.CYLINDER,
         [0.45, 0.24], 0.80),
    ]

    for name, shape, dimensions, z in objects:
        obj = CollisionObject()
        obj.header.frame_id = "world"
        obj.id = name

        primitive = SolidPrimitive()
        primitive.type = shape
        primitive.dimensions = dimensions

        pose = Pose()
        pose.position.x = 1.60
        pose.position.y = 0.0
        pose.position.z = z
        pose.orientation.w = 1.0

        obj.primitives.append(primitive)
        obj.primitive_poses.append(pose)
        obj.operation = CollisionObject.ADD

        request.scene.world.collision_objects.append(obj)

        print("Adding:", name)

    future = client.call_async(request)

    rclpy.spin_until_future_complete(
        node, future, timeout_sec=15.0
    )

    if not future.done() or future.result() is None:
        raise RuntimeError("No planning scene response.")

    if not future.result().success:
        raise RuntimeError("Collision registration failed.")

    print("Planning scene updated successfully.")

finally:
    node.destroy_node()
    rclpy.shutdown()
