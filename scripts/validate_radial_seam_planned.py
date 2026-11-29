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

    ik = IKSolver(node)
    tf = TransformUtils(node)

    print("Waiting for TF initialization...")

    probe = PoseStamped()
    probe.header.frame_id = "world"
    probe.pose.orientation.w = 1.0

    deadline = time.monotonic() + 10.0

    while True:
        rclpy.spin_once(node, timeout_sec=0.1)

        try:
            tf.transform_pose(
                probe,
                "base_link",
                timeout_sec=0.1,
            )
            print("TF initialization successful.")
            break

        except RuntimeError:
            if time.monotonic() > deadline:
                raise RuntimeError(
                    "TF initialization timed out."
                )

    seam = CircularSeam(
        frame_id="weld_seam",
        radius=RADIUS,
        start_angle=0.0,
        end_angle=2.0 * math.pi,
    )

    synchronizer = WeldingSynchronizer(
        seam_radius=RADIUS,
        welding_speed=2.0 * math.pi * RADIUS / DURATION,
        table_motion_fraction=FRACTION,
    )

    generator = CoordinatedSeamTrajectoryGenerator(
        seam=seam,
        synchronizer=synchronizer,
        center_x=1.60,
        center_y=0.0,
        seam_z=HEIGHT,
        orientation=(0.0, 1.0, 0.0, 0.0),
    )

    points = []
    seed = initial

    print("\n=== GENERATING TRAJECTORY ===")

    for i, p in enumerate(generator.generate(num_points=37)):
        pose = PoseStamped()
        pose.header.frame_id = p.frame_id

        alpha = 2.0 * math.pi * i / 36
        phi = START_ANGLE + alpha + p.table_angle

        pose.pose.position.x = 1.60 + RADIUS * math.cos(phi)
        pose.pose.position.y = RADIUS * math.sin(phi)
        pose.pose.position.z = HEIGHT

        s = math.sqrt(0.5)
        c = math.cos(phi / 2)
        h = math.sin(phi / 2)

        pose.pose.orientation.x = s * h
        pose.pose.orientation.y = -s * c
        pose.pose.orientation.z = s * h
        pose.pose.orientation.w = s * c

        pose = tf.transform_pose(
            pose, "base_link", timeout_sec=2.0
        )

        pos = pose.pose.position
        ori = pose.pose.orientation

        result = ik.compute_ik(
            pos.x, pos.y, pos.z,
            ori.x, ori.y, ori.z, ori.w,
            target_link="tcp",
            seed_joint_names=NAMES,
            seed_joint_positions=seed,
        )

        if result is None:
            raise RuntimeError(f"IK failed at point {i + 1}")

        mapping = dict(zip(result[0], result[1]))
        seed = [mapping[name] for name in NAMES]

        points.append({
            "time": p.time_from_start,
            "robot": seed,
            "table": p.table_angle,
        })

    print("IK solutions:", len(points))
    print("First robot position:", points[0]["robot"])
    print("Final robot position:", points[-1]["robot"])

    print("\n=== JOINT CONTINUITY ===")

    for j, name in enumerate(NAMES):
        steps = [
            abs(b["robot"][j] - a["robot"][j])
            for a, b in zip(points, points[1:])
        ]

        largest = max(steps)
        segment = steps.index(largest) + 1

        print(
            f"{name}: max_step={largest:.6f} rad, "
            f"segment={segment}->{segment + 1}"
        )

        for a, b in zip(points, points[1:]):
            speed = abs(
                b["robot"][j] - a["robot"][j]
            ) / (b["time"] - a["time"])

            if speed > VELOCITY[j]:
                raise RuntimeError(
                    f"{name} velocity limit exceeded"
                )

    clearance = float("inf")
    checked = 0

    def validate(q, seam_motion=False):
        global clearance, checked

        for j, value in enumerate(q):
            if not LOWER[j] <= value <= UPPER[j]:
                raise RuntimeError(
                    f"Position limit exceeded: {NAMES[j]}"
                )

        req = GetStateValidity.Request()
        req.group_name = ""
        req.robot_state.is_diff = True
        req.robot_state.joint_state.name = NAMES
        req.robot_state.joint_state.position = q

        response = call(validity, req)

        if not response.valid:
            raise RuntimeError(
                f"Invalid configuration: {q}\n"
                f"Contacts: {response.contacts}"
            )

        req = GetPositionFK.Request()
        req.header.frame_id = "world"
        req.fk_link_names = ["welding_torch"]
        req.robot_state.joint_state.name = NAMES
        req.robot_state.joint_state.position = q

        response = call(fk, req)

        if response.error_code.val != 1:
            raise RuntimeError("Forward kinematics failed.")

        pose = response.pose_stamped[0].pose
        ori = pose.orientation

        if seam_motion:

            ux = 2.0 * (ori.x * ori.z + ori.w * ori.y)
            uy = 2.0 * (ori.y * ori.z - ori.w * ori.x)

            cx = pose.position.x - 1.60
            cy = pose.position.y

            def radial_clearance(z_min, z_max, radius):
                d = ux * ux + uy * uy

                if d > 1e-12:
                    z = -(cx * ux + cy * uy) / d
                    z = max(z_min, min(z_max, z))
                else:
                    z = z_min

                distance = math.hypot(
                    cx + z * ux,
                    cy + z * uy
                )

                return distance - RADIUS - radius

            stem_margin = radial_clearance(
                -0.15, -0.06, 0.004
            )

            body_margin = radial_clearance(
                -0.06, 0.13, 0.01
            )

            margin = min(stem_margin, body_margin)

            clearance = min(clearance, margin)

            if margin < 0.005:
                raise RuntimeError(
                    f"Insufficient radial clearance: "
                    f"{margin * 1000:.3f} mm"
                )

        checked += 1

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

    print("\n=== VALIDATING HOME CONFIGURATION ===")
    validate(initial)

    print("\n=== VALIDATING CIRCULAR MOTION ===")

    for i, (a, b) in enumerate(zip(points, points[1:])):
        validate_segment(
            a["robot"], b["robot"], True
        )
        print(f"Segment {i + 1}/36 passed")

    print("Circular trajectory validation passed.")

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

    print("\n=== VALIDATION SUMMARY ===")
    print("Checked configurations:", checked)
    print("Minimum torch clearance:", clearance * 1000, "mm")
    print("Table start:", points[0]["table"])
    print("Table end:", points[-1]["table"])

    folder = Path.home() / "ros2_ws/results"
    folder.mkdir(exist_ok=True)

    filename = folder / (
        "validated_radial_planned_"
        + datetime.now().strftime("%Y%m%d_%H%M%S")
        + ".json"
    )

    filename.write_text(json.dumps({
        "joint_names": NAMES,
        "initial_robot": initial,
        "radius": RADIUS,
        "height": HEIGHT,
        "start_angle_rad": START_ANGLE,
        "orientation_mode": "radial_inward",
        "table_motion_fraction": FRACTION,
        "checked_configurations": checked,
        "minimum_torch_clearance_m": clearance,
        "approach_points": approach_points,
        "approach_planner": "ompl",
        "points": points,
    }, indent=2))

    print("Trajectory saved:", filename)
    print("VALIDATION PASSED. No motion executed.")

finally:
    node.destroy_node()
    rclpy.shutdown()
