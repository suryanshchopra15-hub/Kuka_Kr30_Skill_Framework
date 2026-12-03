import math
import json
import time
import rclpy

from pathlib import Path
from datetime import datetime
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped
from moveit_msgs.srv import GetStateValidity, GetPositionFK
from moveit_msgs.srv import GetPlanningScene
from moveit_msgs.srv import GetMotionPlan
from moveit_msgs.msg import Constraints, JointConstraint

from robot_skill_planner.planning.ik_solver import IKSolver
from robot_skill_planner.planning.transform_utils import TransformUtils
from robot_skill_welding_cell.circular_seam import CircularSeam
from robot_skill_welding_cell.welding_synchronizer import WeldingSynchronizer
from robot_skill_welding_cell.coordinated_seam_trajectory import (
    CoordinatedSeamTrajectoryGenerator,
)

RADIUS = 0.24
HEIGHT = 0.92
FRACTION = 0.75
START_ANGLE = 3.0 * math.pi / 4.0
DURATION = 72.0

NAMES = [f"joint_{i}" for i in range(1, 7)]

LOWER = [-185, -175, -120, -180, -125, -350]
UPPER = [185, 60, 165, 180, 125, 350]
VELOCITY = [180, 165, 180, 250, 250, 360]

LOWER = list(map(math.radians, LOWER))
UPPER = list(map(math.radians, UPPER))
VELOCITY = list(map(math.radians, VELOCITY))

rclpy.init()

node = Node(
    "coordinated_motion_validator",
    parameter_overrides=[
        Parameter("use_sim_time", value=True)
    ],
)

states = {}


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


try:
    deadline = time.monotonic() + 10

    while len(states) < 2:
        if time.monotonic() > deadline:
            raise RuntimeError("Joint states unavailable.")

        rclpy.spin_once(node, timeout_sec=0.1)

    initial = [states["robot"][n] for n in NAMES]

    if abs(states["table"]["rotary_table_joint"]) > 0.01:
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
        if not client.wait_for_service(timeout_sec=5):
            raise RuntimeError("Required service unavailable.")

    request = GetPlanningScene.Request()
    request.components.components = 24

    objects = {
        obj.id for obj in
        call(scene, request).scene.world.collision_objects
    }

    required = {
        "cell_base", "rotary_table",
        "workpiece_fixture", "workpiece"
    }

    if not required.issubset(objects):
        raise RuntimeError("Welding cell collision objects missing.")


    import os
    import hashlib

    root = Path(__file__).resolve().parents[1]

    if root != Path.home() / "ros2_ws_v3":
        raise RuntimeError("Incorrect workspace.")

    if os.environ.get("ROS_DOMAIN_ID") != "33":
        raise RuntimeError("Incorrect ROS domain.")

    home = [0.0, -1.5708, 1.5708, 0.0, 0.0, 0.0]

    if not all(
        math.isfinite(v) and abs(v-h) <= 0.003
        for v,h in zip(initial, home)
    ):
        raise RuntimeError("Robot must be at home.")

    if abs(states["table"]["rotary_table_joint"]) > 0.003:
        raise RuntimeError("Table must be at zero.")

    plan_file = root / (
        "results/v3/"
        "validated_am_multilayer_continuous_20261203_235224.json"
    )

    plan = json.loads(plan_file.read_text())
    points = plan["points"]

    if plan["joint_names"] != NAMES:
        raise RuntimeError("Incorrect joint names.")

    if len(points) != 370:
        raise RuntimeError("Incorrect trajectory length.")

    if plan["layer_count"] != 10:
        raise RuntimeError("Incorrect layer count.")

    print("Loaded validated ten-layer trajectory.")
    print("Current robot:", initial)
    print("First deposition configuration:", points[0]["robot"])

    checked = 0

    def validate(q, seam_motion=False):
        global checked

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
                f"Invalid approach configuration: {q}; "
                f"contacts: {response.contacts}"
            )

        checked += 1

    validate(initial)

    def validate_segment(a, b, seam_motion=False):
        count = max(
            1,
            math.ceil(
                max(abs(y - x) for x, y in zip(a, b))
                / 0.02
            )
        )

        for i in range(count + 1):
            f = i / count
            q = [
                x + f * (y - x)
                for x, y in zip(a, b)
            ]
            validate(q, seam_motion)

    print("\n=== PLANNING COLLISION-AWARE APPROACH ===")

    planner = node.create_client(
        GetMotionPlan, "/plan_kinematic_path"
    )

    if not planner.wait_for_service(timeout_sec=10):
        raise RuntimeError("Motion planner unavailable.")

    request = GetMotionPlan.Request()
    req = request.motion_plan_request

    req.group_name = "manipulator"
    req.pipeline_id = "ompl"
    req.num_planning_attempts = 5
    req.allowed_planning_time = 5.0

    req.max_velocity_scaling_factor = 0.1
    req.max_acceleration_scaling_factor = 0.1

    req.start_state.is_diff = True
    req.start_state.joint_state.name = NAMES
    req.start_state.joint_state.position = initial

    goal = Constraints()

    for name, position in zip(
        NAMES, points[0]["robot"]
    ):
        constraint = JointConstraint()
        constraint.joint_name = name
        constraint.position = position
        constraint.tolerance_above = 0.0005
        constraint.tolerance_below = 0.0005
        constraint.weight = 1.0

        goal.joint_constraints.append(constraint)

    req.goal_constraints = [goal]

    future = planner.call_async(request)

    rclpy.spin_until_future_complete(
        node, future, timeout_sec=40.0
    )

    if not future.done() or future.result() is None:
        raise RuntimeError("Planning response unavailable.")

    response = future.result().motion_plan_response

    print("MoveIt error code:", response.error_code.val)

    if response.error_code.val != 1:
        raise RuntimeError("OMPL approach planning failed.")

    jt = response.trajectory.joint_trajectory

    if not jt.points:
        raise RuntimeError("Empty approach trajectory.")

    print("OMPL planning time:",
          response.planning_time, "s")

    print("OMPL trajectory points:",
          len(jt.points))

    approach = [initial.copy()]

    for p in jt.points:
        mapping = dict(
            zip(jt.joint_names, p.positions)
        )

        q = [mapping[name] for name in NAMES]

        approach.append(q)

    final_error = max(
        abs(a-b) for a,b in
        zip(approach[-1], points[0]["robot"])
    )

    if final_error > 0.002:
        raise RuntimeError(
            "Planned approach misses exact IK target."
        )

    approach.append(points[0]["robot"].copy())

    print("\n=== VALIDATING PLANNED APPROACH ===")

    approach_points = [
        {"time": 0.0, "robot": approach[0]}
    ]

    elapsed = 0.0

    for a, b in zip(approach, approach[1:]):

        step = max(
            abs(x-y) for x,y in zip(a,b)
        )

        if step < 1e-10:
            continue

        validate_segment(a,b)

        # Slow position-only trajectory timing.
        elapsed += max(0.1, step / 0.15)

        approach_points.append({
            "time": elapsed,
            "robot": b
        })

    if len(approach_points) < 2:
        raise RuntimeError("No approach movement generated.")

    print("Approach waypoints:", len(approach_points))
    print("Approach duration:", elapsed, "s")
    print("Planned approach validation passed.")


    print("\n=== AM APPROACH VALIDATION SUMMARY ===")
    print("Approach configurations checked:", checked)
    print("Approach waypoints:", len(approach_points))
    print("Approach duration [s]:", elapsed)

    plan["scope"] = "multilayer_with_approach_static_scene"
    plan["initial_robot"] = initial
    plan["approach_planner"] = "ompl"
    plan["approach_points"] = approach_points
    plan["approach_checked_configurations"] = checked
    plan["approach_duration_s"] = elapsed
    plan["source_plan"] = plan_file.name
    plan["source_plan_sha256"] = hashlib.sha256(
        plan_file.read_bytes()
    ).hexdigest()

    filename = root / "results/v3" / (
        "validated_am_with_approach_"
        + datetime.now().strftime("%Y%m%d_%H%M%S")
        + ".json"
    )

    with filename.open("x") as file:
        json.dump(plan, file, indent=2, allow_nan=False)

    print("Saved:", filename)
    print("APPROACH VALIDATION PASSED.")
    print("No motion executed.")

finally:
    node.destroy_node()
    rclpy.shutdown()
