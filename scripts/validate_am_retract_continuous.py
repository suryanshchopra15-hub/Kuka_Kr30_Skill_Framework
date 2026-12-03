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
node = Node("am_retract_validator")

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



import time

from geometry_msgs.msg import PoseStamped
from moveit_msgs.srv import GetPositionFK

from robot_skill_planner.planning.ik_solver import IKSolver
from robot_skill_planner.planning.transform_utils import TransformUtils

REPORT = ROOT / (
    "results/v3/"
    "am_material_clearance_20261204_000402.json"
)

report = json.loads(REPORT.read_text())

if not report["validation_passed"]:
    raise RuntimeError("Material validation unavailable.")

if report["source_plan_sha256"] != hashlib.sha256(
    SOURCE.read_bytes()
).hexdigest():
    raise RuntimeError("Material validation source mismatch.")

LOWER = list(map(math.radians,
    [-185, -175, -120, -180, -125, -350]))

UPPER = list(map(math.radians,
    [185, 60, 165, 180, 125, 350]))

VELOCITY = list(map(math.radians,
    [180, 165, 180, 250, 250, 360]))

DISTANCE = 0.050
DURATION = 5.0
COUNT = 11

checked = 0
max_error = 0.0
max_axis_error = 0.0

try:

    fk = node.create_client(
        GetPositionFK, "/compute_fk"
    )

    for client in (apply, scene, validity, fk):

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
        raise RuntimeError("Previous envelope still present.")

    active = True
    set_envelope(10)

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

    def tcp_fk(q):

        req = GetPositionFK.Request()
        req.header.frame_id = "world"
        req.fk_link_names = ["tcp"]
        req.robot_state.joint_state.name = names
        req.robot_state.joint_state.position = q

        response = call(fk, req)

        if response.error_code.val != 1:
            raise RuntimeError("FK failed.")

        stamped = response.pose_stamped[0]

        if stamped.header.frame_id != "world":
            raise RuntimeError("Unexpected FK frame.")

        return stamped.pose

    seed = list(points[-1]["robot"])
    table = points[-1]["table"]

    if abs(table) > 1e-8:
        raise RuntimeError("Unexpected final table position.")

    start = tcp_fk(seed).position

    reference = next(
        p for p in points
        if p["layer"] == 9 and p["waypoint"] == 1
    )

    dz = points[-1]["height"] - reference["height"]

    if not math.isclose(dz, 0.003, abs_tol=1e-8):
        raise RuntimeError("Unexpected layer reference.")

    if abs(reference["table"] - table) > 1e-8:
        raise RuntimeError("Reference table mismatch.")

    slope = [
        (a-b) / dz
        for a,b in zip(seed, reference["robot"])
    ]

    print("Using vertical joint displacement from layers 9 and 10.")


    print("=== FINAL RETRACT PLANNING ===")
    print("Initial TCP height [m]:", start.z)

    retract = [{
        "time": 0.0,
        "robot": seed.copy(),
        "table": table,
    }]

    for i in range(1, COUNT):

        fraction = i / (COUNT - 1)

        pose = PoseStamped()
        pose.header.frame_id = "world"

        pose.pose.position.x = start.x
        pose.pose.position.y = start.y
        pose.pose.position.z = start.z + DISTANCE * fraction

        pose.pose.orientation.x = 1.0

        transformed = tf.transform_pose(
            pose, "base_link", timeout_sec=2.0
        )

        p = transformed.pose.position
        o = transformed.pose.orientation

        increment = DISTANCE / (COUNT - 1)

        predicted = [
            max(LOWER[j], min(UPPER[j],
                value + slope[j] * increment))
            for j, value in enumerate(seed)
        ]

        candidates = []

        def acceptable(q):

            if len(q) != len(names):
                return False

            if not all(
                math.isfinite(v) and LOWER[j] <= v <= UPPER[j]
                for j,v in enumerate(q)
            ):
                return False

            jump = max(abs(a-b) for a,b in zip(q, seed))

            if jump > 0.35:
                print(f"Rejected IK candidate: jump={jump:.6f} rad")
                return False

            actual = tcp_fk(q)

            error = math.dist(
                (actual.position.x,
                 actual.position.y,
                 actual.position.z),
                (pose.pose.position.x,
                 pose.pose.position.y,
                 pose.pose.position.z),
            )

            ori = actual.orientation
            quat = (ori.x, ori.y, ori.z, ori.w)

            qerror = min(
                math.dist(quat, (1.0, 0.0, 0.0, 0.0)),
                math.dist(quat, (-1.0, 0.0, 0.0, 0.0)),
            )

            return error <= 0.0001 and qerror <= 0.001

        for trial_seed in (predicted, seed, predicted):

            result = ik.compute_ik(
                p.x, p.y, p.z,
                o.x, o.y, o.z, o.w,
                target_link="tcp",
                seed_joint_names=names,
                seed_joint_positions=trial_seed,
            )

            if result is None:
                continue

            mapping = dict(zip(result[0], result[1]))
            candidate = [mapping[name] for name in names]

            if acceptable(candidate):
                candidates.append(candidate)
                break

        if not candidates:

            print("Trying local numerical IK refinement.")

            import numpy as np
            from scipy.optimize import least_squares

            lower = np.maximum(LOWER, np.array(seed)-0.35)
            upper = np.minimum(UPPER, np.array(seed)+0.35)

            def residual(q):

                actual = tcp_fk(q.tolist())

                xyz = np.array([
                    actual.position.x,
                    actual.position.y,
                    actual.position.z,
                ])

                target_xyz = np.array([
                    pose.pose.position.x,
                    pose.pose.position.y,
                    pose.pose.position.z,
                ])

                ori = actual.orientation

                quat = np.array([
                    ori.x, ori.y, ori.z, ori.w
                ])

                desired = np.array([1.0, 0.0, 0.0, 0.0])

                if np.dot(quat, desired) < 0:
                    quat = -quat

                return np.concatenate([
                    xyz - target_xyz,
                    0.3 * (quat - desired),
                ])

            solution = least_squares(
                residual,
                np.clip(predicted, lower, upper),
                bounds=(lower, upper),
                max_nfev=60,
                ftol=1e-10,
                xtol=1e-10,
                gtol=1e-10,
            )

            candidate = solution.x.tolist()

            if acceptable(candidate):
                candidates.append(candidate)

        if not candidates:
            raise RuntimeError(
                f"No continuous retract IK at waypoint {i+1}."
            )

        q = min(
            candidates,
            key=lambda v: sum(
                (a-b)**2 for a,b in zip(v, seed)
            ),
        )

        print(
            "Accepted maximum joint step:",
            max(abs(a-b) for a,b in zip(q, seed))
        )

        dt = DURATION / (COUNT - 1)

        for j, (a, b) in enumerate(zip(seed, q)):

            if abs(a-b) > 0.35:
                raise RuntimeError("Retract joint discontinuity.")

            if abs(a-b) / dt > VELOCITY[j]:
                raise RuntimeError("Retract velocity exceeded.")

        slope = [
            (a-b) / increment
            for a,b in zip(q, seed)
        ]

        seed = q.copy()

        retract.append({
            "time": DURATION * fraction,
            "robot": q,
            "table": table,
        })

        print(f"Retract waypoint {i+1}/{COUNT}: IK solved")

    print("\n=== VALIDATING RETRACT ===")

    for i, (a, b) in enumerate(zip(retract, retract[1:])):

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

            for j, value in enumerate(q):

                if not math.isfinite(value):
                    raise RuntimeError("Nonfinite joint value.")

                if not LOWER[j] <= value <= UPPER[j]:
                    raise RuntimeError("Joint limit exceeded.")

            validate(q)

            pose = tcp_fk(q)

            fraction = (i + u) / (COUNT - 1)

            target = (
                start.x,
                start.y,
                start.z + DISTANCE * fraction,
            )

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
                raise RuntimeError("Nonfinite FK result.")

            max_error = max(max_error, error)
            max_axis_error = max(max_axis_error, axis_error)

            if error > 0.002 or axis_error > 1.0:
                raise RuntimeError("Retract accuracy exceeded.")

            checked += 1

        print(f"Retract segment {i+1}/{COUNT-1} passed")

    final = tcp_fk(retract[-1]["robot"]).position

    print("\n=== RETRACT VALIDATION SUMMARY ===")
    print("Waypoints:", len(retract))
    print("Checked configurations:", checked)
    print("Vertical displacement [mm]:", (final.z-start.z)*1000)
    print("Final TCP height [m]:", final.z)
    print("Maximum TCP error [mm]:", max_error*1000)
    print("Maximum torch axis error [deg]:", max_axis_error)

finally:

    try:
        if active:
            remove_envelope()
            print("Temporary material envelope removed.")

    finally:
        node.destroy_node()
        rclpy.shutdown()


plan["scope"] = "complete_am_geometric_plan"
plan["material_validation_report"] = REPORT.name
plan["material_report_sha256"] = hashlib.sha256(
    REPORT.read_bytes()
).hexdigest()

plan["material_validation_passed"] = True
plan["material_checked_configurations"] = report[
    "checked_configurations"
]

plan["retract_points"] = retract
plan["retract_distance_m"] = DISTANCE
plan["retract_duration_s"] = DURATION
plan["retract_checked_configurations"] = checked
plan["retract_maximum_tcp_error_m"] = max_error
plan["retract_maximum_axis_error_deg"] = max_axis_error

plan["complete_motion_duration_s"] = (
    plan["approach_duration_s"]
    + plan["total_duration_s"]
    + DURATION
)

output = ROOT / "results/v3" / (
    "validated_am_complete_continuous_"
    + datetime.now().strftime("%Y%m%d_%H%M%S")
    + ".json"
)

with output.open("x") as file:
    json.dump(plan, file, indent=2, allow_nan=False)

print("Total planned motion duration [s]:",
      plan["complete_motion_duration_s"])
print("Saved:", output)
print("COMPLETE AM GEOMETRIC VALIDATION PASSED.")
print("No robot motion executed.")
