import rclpy
import xml.etree.ElementTree as ET

from rclpy.node import Node
from rcl_interfaces.srv import GetParameters
from moveit_msgs.msg import AllowedCollisionEntry
from moveit_msgs.srv import (
    GetPlanningScene,
    ApplyPlanningScene,
    GetStateValidity,
)

rclpy.init()
node = Node("torch_mount_setup")


def call(service, name, request):
    client = node.create_client(service, name)

    if not client.wait_for_service(timeout_sec=10):
        raise RuntimeError(f"Service unavailable: {name}")

    future = client.call_async(request)

    rclpy.spin_until_future_complete(
        node, future, timeout_sec=15
    )

    if not future.done() or future.result() is None:
        raise RuntimeError(f"No response: {name}")

    return future.result()


try:
    print("=== VERIFYING FIXED MOUNT ===")

    req = GetParameters.Request()
    req.names = ["robot_description"]

    response = call(
        GetParameters,
        "/move_group/get_parameters",
        req
    )

    root = ET.fromstring(
        response.values[0].string_value
    )

    joints = {
        j.find("child").attrib["link"]: j
        for j in root.findall("joint")
    }

    link = "welding_torch"

    while link != "link_6":
        joint = joints[link]

        if joint.attrib["type"] != "fixed":
            raise RuntimeError(
                "Torch mounting is not completely rigid."
            )

        parent = joint.find("parent").attrib["link"]

        print(f"{parent} -> {link}: fixed")

        link = parent

    print("Rigid mounting verified.")

    print("\n=== UPDATING COLLISION MATRIX ===")

    req = GetPlanningScene.Request()
    req.components.components = 128

    response = call(
        GetPlanningScene,
        "/get_planning_scene",
        req
    )

    acm = response.scene.allowed_collision_matrix

    def ensure_entry(name):
        if name in acm.entry_names:
            return

        for row in acm.entry_values:
            row.enabled.append(False)

        acm.entry_names.append(name)

        acm.entry_values.append(
            AllowedCollisionEntry(
                enabled=[False]*len(acm.entry_names)
            )
        )

    ensure_entry("link_6")
    ensure_entry("welding_torch")

    i = acm.entry_names.index("link_6")
    j = acm.entry_names.index("welding_torch")

    acm.entry_values[i].enabled[j] = True
    acm.entry_values[j].enabled[i] = True

    req = ApplyPlanningScene.Request()
    req.scene.is_diff = True
    req.scene.robot_state.is_diff = True
    req.scene.allowed_collision_matrix = acm

    response = call(
        ApplyPlanningScene,
        "/apply_planning_scene",
        req
    )

    if not response.success:
        raise RuntimeError("Collision matrix update failed.")

    print("Allowed pair: link_6 <-> welding_torch")

    print("\n=== HOME CONFIGURATION CHECK ===")

    req = GetStateValidity.Request()
    req.group_name = ""
    req.robot_state.is_diff = True

    req.robot_state.joint_state.name = [
        f"joint_{i}" for i in range(1, 7)
    ]

    req.robot_state.joint_state.position = [
        0.0, -1.5708, 1.5708, 0.0, 0.0, 0.0
    ]

    response = call(
        GetStateValidity,
        "/check_state_validity",
        req
    )

    print("Valid:", response.valid)

    for contact in response.contacts:
        print(
            contact.contact_body_1,
            "<->",
            contact.contact_body_2,
            "Depth:", contact.depth
        )

    if not response.valid:
        raise RuntimeError(
            "Other collisions remain. Do not execute."
        )

    print("HOME VALIDATION PASSED.")
    print("No robot motion commanded.")

finally:
    node.destroy_node()
    rclpy.shutdown()
