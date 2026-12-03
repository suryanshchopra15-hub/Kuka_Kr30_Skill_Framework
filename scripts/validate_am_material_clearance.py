import os
import math
import json
import hashlib

from pathlib import Path
from datetime import datetime

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject
from moveit_msgs.srv import (
    ApplyPlanningScene,
    GetPlanningScene,
    GetStateValidity,
)
from shape_msgs.msg import SolidPrimitive


ROOT = Path(__file__).resolve().parents[1]

if ROOT != Path.home() / "ros2_ws_v3":
    raise RuntimeError("Incorrect workspace.")

if os.environ.get("ROS_DOMAIN_ID") != "33":
    raise RuntimeError("Incorrect ROS domain.")

SOURCE = ROOT / (
    "results/v3/"
    "validated_am_with_approach_20261204_000045.json"
)

plan = json.loads(SOURCE.read_text())
points = plan["points"]
names = plan["joint_names"]

SUBSTRATE_TOP = 1.025
LAYER_HEIGHT = 0.003
OUTER_RADIUS = 0.205

OBJECT_ID = "v3_material_validation_envelope"

if len(points) != 370 or plan["layer_count"] != 10:
    raise RuntimeError("Unexpected trajectory.")

rclpy.init()
node = Node("am_material_clearance_validator")

apply = node.create_client(
    ApplyPlanningScene, "/apply_planning_scene"
)

scene = node.create_client(
    GetPlanningScene, "/get_planning_scene"
)

validity = node.create_client(
    GetStateValidity, "/check_state_validity"
)

active = False


def call(client, request):

    future = client.call_async(request)

    rclpy.spin_until_future_complete(
        node, future, timeout_sec=10.0
    )

    if not future.done() or future.result() is None:
        raise RuntimeError("Service response unavailable.")

    return future.result()


def apply_object(obj):

    req = ApplyPlanningScene.Request()

    req.scene.is_diff = True
    req.scene.robot_state.is_diff = True

    req.scene.world.collision_objects.append(obj)

    if not call(apply, req).success:
        raise RuntimeError("Collision scene update failed.")


def set_envelope(layer):

    height = layer * LAYER_HEIGHT

    obj = CollisionObject()
    obj.header.frame_id = "world"
    obj.id = OBJECT_ID

    primitive = SolidPrimitive()
    primitive.type = SolidPrimitive.CYLINDER

    primitive.dimensions = [
        height, OUTER_RADIUS
    ]

    pose = Pose()
    pose.position.x = 1.60
    pose.position.y = 0.0
    pose.position.z = SUBSTRATE_TOP + height / 2

    pose.orientation.w = 1.0

    obj.primitives.append(primitive)
    obj.primitive_poses.append(pose)
    obj.operation = CollisionObject.ADD

    apply_object(obj)


def remove_envelope():

    obj = CollisionObject()
    obj.header.frame_id = "world"
    obj.id = OBJECT_ID
    obj.operation = CollisionObject.REMOVE

    apply_object(obj)


def validate(q):

    req = GetStateValidity.Request()

    req.group_name = ""
    req.robot_state.is_diff = True
    req.robot_state.joint_state.name = names
    req.robot_state.joint_state.position = q

    result = call(validity, req)

    if not result.valid:
        raise RuntimeError(
            f"Invalid configuration: {q}\n"
            f"Contacts: {result.contacts}"
        )


checked = 0
current_layer = 0
layer_checks = {}

try:

    for client in (apply, scene, validity):
        if not client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError("Required service unavailable.")

    req = GetPlanningScene.Request()
    req.components.components = 24

    objects = {
        obj.id for obj in
        call(scene, req).scene.world.collision_objects
    }

    required = {
        "cell_base", "rotary_table",
        "workpiece_fixture", "workpiece",
    }

    if not required.issubset(objects):
        raise RuntimeError("Original collision objects missing.")

    if OBJECT_ID in objects:
        raise RuntimeError(
            "Previous validation envelope still present."
        )

    print("=== ACCUMULATED MATERIAL VALIDATION ===")

    for i, (a, b) in enumerate(zip(points, points[1:])):

        layer = max(a["layer"], b["layer"])

        if layer != current_layer:

            active = True
            set_envelope(layer)

            current_layer = layer

            print(
                f"Layer {layer}: "
                f"envelope height = "
                f"{layer * LAYER_HEIGHT * 1000:.1f} mm"
            )

        subdivisions = max(
            4,
            math.ceil(
                max(
                    abs(y-x) for x,y in
                    zip(a["robot"], b["robot"])
                ) / 0.02
            ),
        )

        for k in range(subdivisions + 1):

            u = k / subdivisions

            q = [
                x + u * (y-x)
                for x,y in zip(a["robot"], b["robot"])
            ]

            validate(q)

            checked += 1

            layer_checks[layer] = (
                layer_checks.get(layer, 0) + 1
            )

        print(f"Segment {i+1}/369 passed")

finally:

    try:
        if active:
            remove_envelope()
            print("Temporary material envelope removed.")

    finally:
        node.destroy_node()
        rclpy.shutdown()


output = ROOT / "results/v3" / (
    "am_material_clearance_"
    + datetime.now().strftime("%Y%m%d_%H%M%S")
    + ".json"
)

with output.open("x") as file:

    json.dump({
        "source_plan": SOURCE.name,
        "source_plan_sha256": hashlib.sha256(
            SOURCE.read_bytes()
        ).hexdigest(),
        "envelope_type": "conservative_solid_cylinder",
        "outer_radius_m": OUTER_RADIUS,
        "layer_height_m": LAYER_HEIGHT,
        "checked_configurations": checked,
        "layer_checks": layer_checks,
        "validation_passed": True,
    }, file, indent=2)

print("\n=== VALIDATION SUMMARY ===")
print("Checked configurations:", checked)
print("Layers validated:", len(layer_checks))
print("Saved:", output)
print("MATERIAL ENVELOPE VALIDATION PASSED.")
print("No robot motion executed.")
