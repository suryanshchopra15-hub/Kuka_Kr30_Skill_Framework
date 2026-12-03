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
LAYERS = PATH.generate()
TRANSITION_DURATION = 2.0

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


def generate_targets():
    targets = []

    for index, layer in enumerate(LAYERS):

        reverse = index % 2 == 1
        ordered = list(reversed(layer)) if reverse else layer

        for j, (x, y, z) in enumerate(ordered):

            f = j / (len(ordered) - 1)
            progress = 1.0 - f if reverse else f

            alpha = 2.0 * math.pi * progress
            theta = -FRACTION * alpha

            targets.append({
                "layer": index + 1,
                "waypoint": j + 1,
                "material_angle": PATH.start_angle + alpha,
                "table": theta,
                "height": SEAM_Z + z,
                "time": (
                    index * (DURATION + TRANSITION_DURATION)
                    + DURATION * f
                ),
            })

    return targets


def target_at(a, b, u):

    alpha = a["material_angle"] + u * (
        b["material_angle"] - a["material_angle"]
    )

    theta = a["table"] + u * (
        b["table"] - a["table"]
    )

    z = a["height"] + u * (
        b["height"] - a["height"]
    )

    phi = alpha + theta

    return (
        CENTER_X + PATH.radius * math.cos(phi),
        CENTER_Y + PATH.radius * math.sin(phi),
        z,
    ), theta


try:

    print("=== V3 MULTILAYER VALIDATION ===")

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

    targets = generate_targets()

    reference_file = (
        ROOT / "results/v3/"
        "validated_am_layer1_20261203_234404.json"
    )

    reference = json.loads(reference_file.read_text())

    first_layer = reference["points"]
    n = PATH.points_per_layer

    if reference["joint_names"] != NAMES:
        raise RuntimeError("Reference joint names differ.")

    if len(first_layer) != n:
        raise RuntimeError("Reference waypoint count differs.")

    if not math.isclose(reference["radius"], PATH.radius):
        raise RuntimeError("Reference radius differs.")

    if not math.isclose(
        reference["height"], SEAM_Z + PATH.first_height
    ):
        raise RuntimeError("Reference height differs.")

    if not math.isclose(
        reference["table_motion_fraction"], FRACTION
    ):
        raise RuntimeError("Reference table fraction differs.")

    print("Using validated first-layer reference.")


    for i, spec in enumerate(targets):

        target, theta = target_at(spec, spec, 0.0)

        pose = PoseStamped()
        pose.header.frame_id = "world"

        (
            pose.pose.position.x,
            pose.pose.position.y,
            pose.pose.position.z,
        ) = target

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

        if spec["layer"] == 1:

            ref = first_layer[i]

            if abs(ref["table"] - theta) > 1e-8:
                raise RuntimeError("Reference angle mismatch.")

            candidates = [list(ref["robot"])]

        else:

            ref_index = (
                (spec["layer"] - 2) * n
                + n - spec["waypoint"]
            )

            reference_seed = points[ref_index]["robot"]

            candidates = []

            for trial_seed in (reference_seed, seed):

                result = ik.compute_ik(
                    p.x, p.y, p.z,
                    o.x, o.y, o.z, o.w,
                    target_link="tcp",
                    seed_joint_names=NAMES,
                    seed_joint_positions=trial_seed,
                )

                if result is None:
                    continue

                mapping = dict(zip(result[0], result[1]))
                q = [mapping[name] for name in NAMES]

                candidates.append(q)

                if max(
                    abs(a-b) for a,b in zip(q, seed)
                ) <= 0.35:
                    break

        accepted = []

        for q in candidates:

            if len(q) != len(NAMES):
                continue

            if not all(
                math.isfinite(v) and LOWER[j] <= v <= UPPER[j]
                for j, v in enumerate(q)
            ):
                continue

            if points:
                step = max(
                    abs(a-b) for a,b in zip(q, seed)
                )

                if step > 0.35:
                    continue

            accepted.append(q)

        if not accepted:

            jumps = [
                max(abs(a-b) for a,b in zip(q, seed))
                for q in candidates
            ]

            raise RuntimeError(
                f"No continuous IK solution: "
                f"layer {spec['layer']}, "
                f"waypoint {spec['waypoint']}, "
                f"candidate jumps={jumps}"
            )

        seed = min(
            accepted,
            key=lambda q: sum(
                (a-b)**2 for a,b in zip(q, seed)
            ),
        )

        points.append({
            **spec,
            "robot": seed.copy(),
        })

        print(
            f"Layer {spec['layer']}/{len(LAYERS)}, "
            f"waypoint {spec['waypoint']}: continuous configuration accepted"
        )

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

    max_table_speed = 0.0
    transitions = 0

    for a, b in zip(points, points[1:]):

        dt = b["time"] - a["time"]

        if dt <= 0:
            raise RuntimeError("Invalid trajectory timing.")

        speed = abs(b["table"] - a["table"]) / dt
        max_table_speed = max(max_table_speed, speed)

        if speed > 1.0:
            raise RuntimeError("Table speed limit exceeded.")

        if a["layer"] != b["layer"]:

            transitions += 1

            if abs(a["table"] - b["table"]) > 1e-9:
                raise RuntimeError("Table moved during transition.")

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

            target, table_angle = target_at(a, b, u)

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

    print("Accepted joint configurations:", len(points))
    print("Checked configurations:", checked)
    print("Maximum TCP error [mm]:", max_error * 1000)
    print("Maximum torch axis error [deg]:", max_axis_error)
    print("Table start [deg]:", math.degrees(points[0]["table"]))
    print("Table end [deg]:", math.degrees(points[-1]["table"]))
    print("Layers:", len(LAYERS))
    print("Layer transitions:", transitions)
    print("Layer duration [s]:", DURATION)
    print("Maximum table speed [rad/s]:", max_table_speed)
    print("Total trajectory duration [s]:", points[-1]["time"])

    if max_error > 0.002:
        raise RuntimeError("TCP interpolation error exceeds 2 mm.")

    if max_axis_error > 1.0:
        raise RuntimeError("Torch axis error exceeds 1 degree.")

    folder = ROOT / "results/v3"
    folder.mkdir(parents=True, exist_ok=True)

    filename = folder / (
        "validated_am_multilayer_continuous_"
        + datetime.now().strftime("%Y%m%d_%H%M%S")
        + ".json"
    )

    filename.write_text(json.dumps({
        "scope": "multilayer_no_approach_static_scene",
        "layer_count": len(LAYERS),
        "transition_count": transitions,
        "transition_duration_s": TRANSITION_DURATION,
        "total_duration_s": points[-1]["time"],
        "joint_names": NAMES,
        "radius": PATH.radius,
        "first_height": SEAM_Z + PATH.first_height,
        "layer_height": PATH.layer_height,
        "maximum_table_speed_rad_s": max_table_speed,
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
