import os
import math
import json
import time

from pathlib import Path
from datetime import datetime

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped

from moveit_msgs.srv import (
    GetStateValidity,
    GetPositionFK,
    GetPlanningScene,
)

from robot_skill_planner.planning.ik_solver import IKSolver
from robot_skill_planner.planning.transform_utils import TransformUtils

from robot_skill_welding_cell.cylindrical_shell_path import (
    CylindricalShellPath,
)


ROOT = Path(__file__).resolve().parents[1]

assert ROOT == Path.home() / "ros2_ws_v3"
assert os.environ.get("ROS_DOMAIN_ID") == "33"

PATH = CylindricalShellPath()
LAYER = PATH.layer(0)

CENTER_X = 1.60
CENTER_Y = 0.0
SEAM_Z = 0.920

FRACTION = 0.75
DURATION = PATH.layer_duration
NAMES = [f"joint_{i}" for i in range(1, 7)]

LOWER = list(map(math.radians,
    [-185, -175, -120, -180, -125, -350]))

UPPER = list(map(math.radians,
    [185, 60, 165, 180, 125, 350]))

VELOCITY = list(map(math.radians,
    [180, 165, 180, 250, 250, 360]))

states = {}

rclpy.init()

node = Node(
    "am_first_layer_validator",
    parameter_overrides=[
        Parameter("use_sim_time", value=True)
    ],
)


def robot_callback(msg):
    states["robot"] = dict(zip(msg.name, msg.position))


def table_callback(msg):
    states["table"] = dict(zip(msg.name, msg.position))


node.create_subscription(
    JointState, "/joint_states",
    robot_callback, qos_profile_sensor_data
)

node.create_subscription(
    JointState, "/welding_cell/joint_states",
    table_callback, qos_profile_sensor_data
)


def call(client, request):
    future = client.call_async(request)

    rclpy.spin_until_future_complete(
        node, future, timeout_sec=10.0
    )

    if not future.done() or future.result() is None:
        raise RuntimeError("Service response unavailable.")

    return future.result()


def target_at(fraction):
    alpha = 2.0 * math.pi * fraction
    theta = -FRACTION * alpha
    phi = PATH.start_angle + alpha + theta

    return (
        CENTER_X + PATH.radius * math.cos(phi),
        CENTER_Y + PATH.radius * math.sin(phi),
        SEAM_Z + PATH.first_height,
    ), theta


try:

    print("=== V3 FIRST LAYER VALIDATION ===")

    deadline = time.monotonic() + 10.0

    while len(states) < 2:
        if time.monotonic() > deadline:
            raise RuntimeError("Joint states unavailable.")

        rclpy.spin_once(node, timeout_sec=0.1)

    initial = [states["robot"][n] for n in NAMES]

    table_start = states["table"]["rotary_table_joint"]

    if not math.isfinite(table_start) or abs(table_start) > 0.003:
        raise RuntimeError("Rotary table must be at zero.")

    validity = node.create_client(
        GetStateValidity, "/check_state_validity"
    )

    fk = node.create_client(
        GetPositionFK, "/compute_fk"
    )

    scene = node.create_client(
        GetPlanningScene, "/get_planning_scene"
    )

    for client in (validity, fk, scene):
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
        raise RuntimeError("Collision objects missing.")

    ik = IKSolver(node)
    tf = TransformUtils(node)

    probe = PoseStamped()
    probe.header.frame_id = "world"
    probe.pose.orientation.w = 1.0

    deadline = time.monotonic() + 10.0

    while True:
        rclpy.spin_once(node, timeout_sec=0.1)

        try:
            tf.transform_pose(
                probe, "base_link", timeout_sec=0.1
            )
            break

        except RuntimeError:
            if time.monotonic() > deadline:
                raise RuntimeError("TF unavailable.")

    points = []
    seed = initial

    print("\n=== SOLVING INVERSE KINEMATICS ===")

    for i, (x, y, z) in enumerate(LAYER):

        f = i / (len(LAYER) - 1)
        theta = -FRACTION * 2.0 * math.pi * f

        pose = PoseStamped()
        pose.header.frame_id = "world"

        pose.pose.position.x = (
            CENTER_X + x * math.cos(theta)
            - y * math.sin(theta)
        )

        pose.pose.position.y = (
            CENTER_Y + x * math.sin(theta)
            + y * math.cos(theta)
        )

        pose.pose.position.z = SEAM_Z + z

        ori = PATH.orientation_xyzw

        (
            pose.pose.orientation.x,
            pose.pose.orientation.y,
            pose.pose.orientation.z,
            pose.pose.orientation.w,
        ) = ori

        pose = tf.transform_pose(
            pose, "base_link", timeout_sec=2.0
        )

        p = pose.pose.position
        o = pose.pose.orientation

        result = ik.compute_ik(
            p.x, p.y, p.z,
            o.x, o.y, o.z, o.w,
            target_link="tcp",
            seed_joint_names=NAMES,
            seed_joint_positions=seed,
        )

        if result is None:
            raise RuntimeError(
                f"IK failed at waypoint {i + 1}"
            )

        mapping = dict(zip(result[0], result[1]))
        seed = [mapping[name] for name in NAMES]

        points.append({
            "time": DURATION * f,
            "robot": seed.copy(),
            "table": theta,
        })

        print(f"Waypoint {i+1}/{len(LAYER)}: IK solved")

    print("\n=== CHECKING JOINT CONTINUITY ===")

    for j, name in enumerate(NAMES):

        steps = [
            abs(b["robot"][j] - a["robot"][j])
            for a, b in zip(points, points[1:])
        ]

        largest = max(steps)

        print(f"{name}: max step = {largest:.6f} rad")

        if largest > 0.35:
            raise RuntimeError(
                f"Large joint discontinuity: {name}"
            )

        for a, b in zip(points, points[1:]):
            speed = abs(
                b["robot"][j] - a["robot"][j]
            ) / (b["time"] - a["time"])

            if speed > VELOCITY[j]:
                raise RuntimeError(
                    f"Velocity limit exceeded: {name}"
                )

    checked = 0
    max_error = 0.0
    max_axis_error = 0.0

    print("\n=== COLLISION AND FK VALIDATION ===")

    for i, (a, b) in enumerate(zip(points, points[1:])):

        subdivisions = max(
            4,
            math.ceil(
                max(abs(y-x) for x,y in
                    zip(a["robot"], b["robot"])) / 0.02
            ),
        )

        for k in range(subdivisions + 1):

            u = k / subdivisions

            q = [
                x + u * (y-x)
                for x,y in zip(a["robot"], b["robot"])
            ]

            for j, value in enumerate(q):
                if not math.isfinite(value):
                    raise RuntimeError("Nonfinite joint value.")

                if not LOWER[j] <= value <= UPPER[j]:
                    raise RuntimeError(
                        f"Joint limit exceeded: {NAMES[j]}"
                    )

            req = GetStateValidity.Request()
            req.group_name = ""
            req.robot_state.is_diff = True
            req.robot_state.joint_state.name = NAMES
            req.robot_state.joint_state.position = q

            response = call(validity, req)

            if not response.valid:
                raise RuntimeError(
                    f"Collision or invalid state at segment {i+1}\n"
                    f"{response.contacts}"
                )

            req = GetPositionFK.Request()
            req.header.frame_id = "world"
            req.fk_link_names = ["tcp"]
            req.robot_state.joint_state.name = NAMES
            req.robot_state.joint_state.position = q

            response = call(fk, req)

            if response.error_code.val != 1:
                raise RuntimeError("FK failed.")

            stamped = response.pose_stamped[0]

            if stamped.header.frame_id != "world":
                raise RuntimeError("Unexpected FK frame.")

            pose = stamped.pose

            fraction = (i + u) / (len(points)-1)

            target, table_angle = target_at(fraction)

            if not -6.283185 <= table_angle <= 6.283185:
                raise RuntimeError("Table limit exceeded.")

            error = math.dist(
                (
                    pose.position.x,
                    pose.position.y,
                    pose.position.z,
                ),
                target,
            )

            o = pose.orientation

            axis_z = 1.0 - 2.0 * (o.x**2 + o.y**2)

            axis_error = math.degrees(
                math.acos(max(-1.0, min(1.0, -axis_z)))
            )

            if not all(map(math.isfinite, (error, axis_error))):
                raise RuntimeError("Invalid FK result.")

            max_error = max(max_error, error)
            max_axis_error = max(max_axis_error, axis_error)

            checked += 1

        print(f"Segment {i+1}/{len(points)-1} passed")

    print("\n=== VALIDATION SUMMARY ===")

    print("IK solutions:", len(points))
    print("Checked configurations:", checked)
    print("Maximum TCP error [mm]:", max_error * 1000)
    print("Maximum torch axis error [deg]:", max_axis_error)
    print("Table start [deg]:", math.degrees(points[0]["table"]))
    print("Table end [deg]:", math.degrees(points[-1]["table"]))
    print("Layer duration [s]:", DURATION)

    if max_error > 0.002:
        raise RuntimeError("TCP interpolation error exceeds 2 mm.")

    if max_axis_error > 1.0:
        raise RuntimeError("Torch axis error exceeds 1 degree.")

    folder = ROOT / "results/v3"
    folder.mkdir(parents=True, exist_ok=True)

    filename = folder / (
        "validated_am_layer1_"
        + datetime.now().strftime("%Y%m%d_%H%M%S")
        + ".json"
    )

    filename.write_text(json.dumps({
        "scope": "first_layer_only_no_approach",
        "joint_names": NAMES,
        "radius": PATH.radius,
        "height": SEAM_Z + PATH.first_height,
        "orientation_mode": "vertical_downward",
        "table_motion_fraction": FRACTION,
        "checked_configurations": checked,
        "maximum_tcp_error_m": max_error,
        "maximum_axis_error_deg": max_axis_error,
        "points": points,
    }, indent=2))

    print("Saved:", filename)
    print("VALIDATION PASSED. No motion executed.")

finally:
    node.destroy_node()
    rclpy.shutdown()
