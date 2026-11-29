import json
import os
import math
import time
import sys
import rclpy

from pathlib import Path
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState

from robot_skill_planner.planning.trajectory_executor import (
    TrajectoryExecutor,
)

from robot_skill_welding_cell.synchronized_trajectory import (
    SynchronizedTrajectory,
    SynchronizedTrajectoryPoint,
)

from robot_skill_welding_cell.synchronized_trajectory_executor import (
    SynchronizedTrajectoryExecutor,
)

from moveit_msgs.srv import GetPlanningScene
from moveit_msgs.srv import GetStateValidity
from trajectory_msgs.msg import (
    JointTrajectory,
    JointTrajectoryPoint,
)

if len(sys.argv) not in (2, 3):
    raise RuntimeError("Provide the validated JSON file.")

resume = len(sys.argv) == 3

if resume and sys.argv[2] != "--resume-from-approach":
    raise RuntimeError("Unknown execution option.")

data = json.loads(Path(sys.argv[1]).read_text())

names = data["joint_names"]
points = data["points"]
approach_points = data["approach_points"]

if data.get("orientation_mode") != "radial_inward":
    raise RuntimeError("Not a validated radial trajectory.")

if data.get("approach_planner") != "ompl":
    raise RuntimeError("Validated OMPL approach missing.")

if len(approach_points) < 2:
    raise RuntimeError("Invalid approach trajectory.")

if len(points) != 37:
    raise RuntimeError("Unexpected circular trajectory size.")

if abs(points[-1]["table"] + 1.5 * math.pi) > 1e-6:
    raise RuntimeError("Unexpected final table angle.")

rclpy.init()

node = Node(
    "validated_motion_executor",
    parameter_overrides=[
        Parameter("use_sim_time", value=True)
    ],
)

states = {}
state_stamps = {}


def robot_callback(msg):
    states["robot"] = dict(zip(msg.name, msg.position))
    state_stamps["robot"] = (
        msg.header.stamp.sec * 1000000000
        + msg.header.stamp.nanosec
    )


def table_callback(msg):
    states["table"] = dict(zip(msg.name, msg.position))
    state_stamps["table"] = (
        msg.header.stamp.sec * 1000000000
        + msg.header.stamp.nanosec
    )


node.create_subscription(
    JointState, "/joint_states",
    robot_callback, qos_profile_sensor_data
)

node.create_subscription(
    JointState, "/welding_cell/joint_states",
    table_callback, qos_profile_sensor_data
)


def read_states():
    states.clear()
    deadline = time.monotonic() + 30.0

    while (
        len(states) < 2
        or node.get_clock().now().nanoseconds == 0
    ):
        if time.monotonic() > deadline:
            raise RuntimeError("Joint states or clock unavailable.")

        rclpy.spin_once(node, timeout_sec=0.1)

    robot = [states["robot"][n] for n in names]
    table = states["table"]["rotary_table_joint"]

    return robot, table


def maximum_error(a, b):
    return max(abs(x - y) for x, y in zip(a, b))


def wait_for_final_settling(target_robot=None, target_table=None):

    if target_robot is None:
        target_robot = points[-1]["robot"]

    if target_table is None:
        target_table = points[-1]["table"]


    print("\n=== FINAL ENDPOINT SETTLING ===")

    from collections import Counter

    diagnostic_counts = Counter()

    tolerance = 0.01
    stable_duration_ns = 200000000
    deadline = time.monotonic() + 30.0

    stable_samples = 0
    stable_since = None

    last_robot_stamp = 0
    last_table_stamp = 0
    last_sample = None

    start_ns = node.get_clock().now().nanoseconds

    while time.monotonic() < deadline:

        rclpy.spin_once(node, timeout_sec=0.1)

        if len(state_stamps) < 2:
            diagnostic_counts["Missing joint states"] += 1
            continue

        rs = state_stamps["robot"]
        ts = state_stamps["table"]

        now = node.get_clock().now().nanoseconds

        if now == 0 or rs == 0 or ts == 0:
            diagnostic_counts["Zero timestamp"] += 1
            continue

        if min(rs, ts) < start_ns:
            diagnostic_counts["Measurement older than verification start"] += 1
            continue

        if rs <= last_robot_stamp:
            diagnostic_counts["Robot timestamp not advancing"] += 1
            continue

        if ts <= last_table_stamp:
            diagnostic_counts["Table timestamp not advancing"] += 1
            continue

        # Reject stale or poorly aligned measurements.

        if abs(now-rs) > 250000000:
            diagnostic_counts["Robot clock age exceeds 250 ms"] += 1
            continue

        if abs(now-ts) > 250000000:
            diagnostic_counts["Table clock age exceeds 250 ms"] += 1
            continue

        if abs(rs-ts) > 100000000:
            diagnostic_counts["Robot-table timestamps differ by over 100 ms"] += 1
            continue

        last_robot_stamp = rs
        last_table_stamp = ts

        sample_time = min(rs, ts)

        robot = [states["robot"][n] for n in names]
        table = states["table"]["rotary_table_joint"]

        if not all(
            math.isfinite(v) for v in robot + [table]
        ):
            stable_samples = 0
            stable_since = None
            continue

        robot_error = maximum_error(
            robot, target_robot
        )

        table_error = abs(
            table-target_table
        )

        if (
            last_sample is not None
            and sample_time-last_sample > 100000000
        ):
            stable_samples = 0
            stable_since = None

        last_sample = sample_time
        diagnostic_counts["Accepted sample pairs"] += 1

        if (
            robot_error <= tolerance
            and table_error <= tolerance
        ):

            if stable_since is None:
                stable_since = sample_time

            stable_samples += 1

            stable_time = sample_time-stable_since

            if (
                stable_samples >= 3
                and stable_time >= stable_duration_ns
            ):

                print("Stable samples:", stable_samples)

                print(
                    "Stable duration:",
                    stable_time / 1e9,
                    "simulation seconds"
                )

                print("Robot error:", robot_error, "rad")
                print("Table error:", table_error, "rad")
                print("ENDPOINT SETTLING PASSED.")

                return robot, table

        else:
            stable_samples = 0
            stable_since = None

    print("\n=== SETTLING DIAGNOSTICS ===")

    for reason, count in diagnostic_counts.items():
        print(f"{reason}: {count}")

    now = node.get_clock().now().nanoseconds

    print("Simulation clock:", now / 1e9)
    print("Verification start:", start_ns / 1e9)

    for name, stamp in state_stamps.items():

        print(f"{name} timestamp:", stamp / 1e9)
        print(f"{name} age:", (now-stamp)/1e6, "ms")

    if len(state_stamps) == 2:

        print(
            "Robot-table timestamp difference:",
            abs(
                state_stamps["robot"] -
                state_stamps["table"]
            ) / 1e6,
            "ms"
        )

    if "robot" in states:

        robot = [
            states["robot"].get(n, float("nan"))
            for n in names
        ]

        print("Actual robot positions:", robot)
        print("Target robot positions:", target_robot)

        print(
            "Robot endpoint error:",
            maximum_error(robot, target_robot)
        )

    if "table" in states:

        table = states["table"].get(
            "rotary_table_joint", float("nan")
        )

        print("Actual table position:", table)
        print("Target table position:", target_table)

        print(
            "Table endpoint error:",
            abs(table-target_table)
        )

    print("Stable samples:", stable_samples)

    raise RuntimeError(
        "Endpoint settling timeout. "
        "Final tolerance not verified."
    )


try:

    if os.environ.get("RADIAL_ENDPOINT_CHECK_ONLY") == "home":

        print("Home settling verification only.")
        print("No robot motion will be commanded.")

        robot, table = wait_for_final_settling(
            target_robot=data["initial_robot"],
            target_table=points[0]["table"]
        )

        print("Robot positions:", robot)
        print("Table position:", table)
        print("READ-ONLY HOME VERIFICATION PASSED.")

        raise SystemExit(0)

    if os.environ.get("RADIAL_ENDPOINT_CHECK_ONLY") == "1":

        print("Endpoint verification only.")
        print("No robot motion will be commanded.")

        final_robot, final_table = wait_for_final_settling()

        print("Final robot positions:", final_robot)
        print("Final table position:", final_table)
        print("READ-ONLY ENDPOINT VERIFICATION PASSED.")

        raise SystemExit(0)

    print("\n=== PRE-EXECUTION CHECKS ===")

    scene = node.create_client(
        GetPlanningScene, "/get_planning_scene"
    )

    if not scene.wait_for_service(timeout_sec=5.0):
        raise RuntimeError("Planning scene unavailable.")

    request = GetPlanningScene.Request()
    request.components.components = 152

    future = scene.call_async(request)

    rclpy.spin_until_future_complete(
        node, future, timeout_sec=10.0
    )

    if not future.done() or future.result() is None:
        raise RuntimeError("Planning scene response unavailable.")

    objects = {
        obj.id for obj in
        future.result().scene.world.collision_objects
    }

    required = {
        "cell_base", "rotary_table",
        "workpiece_fixture", "workpiece"
    }

    if not required.issubset(objects):
        raise RuntimeError("Collision objects missing.")

    current_robot, current_table = read_states()

    if not resume and maximum_error(
        current_robot, data["initial_robot"]
    ) > 0.003:
        raise RuntimeError(
            "Robot differs from validated initial position."
        )

    if abs(current_table - points[0]["table"]) > 0.003:
        raise RuntimeError("Table is not at validated start.")

    acm = future.result().scene.allowed_collision_matrix

    i = acm.entry_names.index("link_6")
    j = acm.entry_names.index("welding_torch")

    if not (
        acm.entry_values[i].enabled[j]
        and acm.entry_values[j].enabled[i]
    ):
        raise RuntimeError("Torch mounting configuration missing.")

    print("Torch mounting configuration verified.")
    print("Initial configuration verified.")
    print("Collision objects present.")
    print("Welding remains disabled.")

    robot_executor = TrajectoryExecutor(node)
    sync_executor = SynchronizedTrajectoryExecutor(node)

    trajectory = SynchronizedTrajectory(
        robot_joint_names=tuple(names),
        table_joint_name="rotary_table_joint",
        points=[
            SynchronizedTrajectoryPoint(
                time_from_start=p["time"],
                robot_positions=tuple(p["robot"]),
                table_position=p["table"],
            )
            for p in points
        ],
    )

    print("\n=== INITIAL APPROACH ===")

    if not resume:
        approach = JointTrajectory()
        approach.joint_names = names

        for p in approach_points:

            waypoint = JointTrajectoryPoint()
            waypoint.positions = p["robot"]

            ns = round(p["time"] * 1e9)

            waypoint.time_from_start.sec = ns // 1000000000
            waypoint.time_from_start.nanosec = ns % 1000000000

            approach.points.append(waypoint)

        print("Executing validated OMPL approach.")
        print("Approach waypoints:", len(approach.points))
        print("Approach duration:",
              approach_points[-1]["time"], "s")

        approach_success = robot_executor.execute_trajectory(
            approach
        )

        if not approach_success:
            raise RuntimeError("Approach execution failed.")
    else:
        print("Resuming from existing approach position.")

    print("Checking robot settling...")

    deadline = time.monotonic() + 60.0
    stable_samples = 0

    while time.monotonic() < deadline:
        current_robot, current_table = read_states()

        approach_error = maximum_error(
            current_robot, points[0]["robot"]
        )

        table_error = abs(
            current_table - points[0]["table"]
        )

        if approach_error <= 0.003 and table_error <= 0.003:
            stable_samples += 1
        else:
            stable_samples = 0

        if stable_samples >= 3:
            break

    print("Approach joint error:", approach_error, "rad")

    for name, actual, target in zip(
        names, current_robot, points[0]["robot"]
    ):
        print(
            f"{name}: error={abs(actual-target):.8f} rad"
        )

    if stable_samples < 3:
        raise RuntimeError(
            "Robot did not settle within the required tolerance."
        )

    validity = node.create_client(
        GetStateValidity, "/check_state_validity"
    )

    if not validity.wait_for_service(timeout_sec=10):
        raise RuntimeError("Collision service unavailable.")

    # Check measured configuration and the small transition
    # to the exact first circular trajectory point.

    for fraction in (0.0, 0.25, 0.5, 0.75, 1.0):

        q = [
            a + fraction * (b-a)
            for a,b in zip(
                current_robot, points[0]["robot"]
            )
        ]

        request = GetStateValidity.Request()
        request.group_name = ""
        request.robot_state.is_diff = True
        request.robot_state.joint_state.name = names
        request.robot_state.joint_state.position = q

        future = validity.call_async(request)

        rclpy.spin_until_future_complete(
            node, future, timeout_sec=10.0
        )

        if not future.done() or future.result() is None:
            raise RuntimeError("Collision response unavailable.")

        if not future.result().valid:
            raise RuntimeError(
                f"Approach transition invalid: "
                f"{future.result().contacts}"
            )

    print("Approach configuration collision check passed.")
    print("Approach completed successfully.")

    print("\n=== COORDINATED DRY RUN ===")
    print("Trajectory points:", len(points))
    print("Duration:", points[-1]["time"], "simulation seconds")

    success = sync_executor.execute(trajectory)

    if not success:
        raise RuntimeError("Coordinated execution failed.")

    final_robot, final_table = wait_for_final_settling()

    robot_error = maximum_error(
        final_robot, points[-1]["robot"]
    )

    table_error = abs(
        final_table - points[-1]["table"]
    )

    print("\n=== EXECUTION RESULTS ===")
    print("Final robot positions:", final_robot)
    print("Final table position:", final_table)
    print("Maximum final robot joint error:", robot_error, "rad")
    print("Final table error:", table_error, "rad")

    if robot_error > 0.01 or table_error > 0.01:
        raise RuntimeError("Final position tolerance exceeded.")

    print("RADIAL SEAM DRY RUN COMPLETED SUCCESSFULLY.")

finally:
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
