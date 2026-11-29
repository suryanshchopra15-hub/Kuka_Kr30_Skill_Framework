import json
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

if len(sys.argv) not in (2, 3):
    raise RuntimeError("Provide the validated JSON file.")

resume = len(sys.argv) == 3

if resume and sys.argv[2] != "--resume-from-approach":
    raise RuntimeError("Unknown execution option.")

data = json.loads(Path(sys.argv[1]).read_text())

names = data["joint_names"]
points = data["points"]

rclpy.init()

node = Node(
    "validated_motion_executor",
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


try:
    print("\n=== PRE-EXECUTION CHECKS ===")

    scene = node.create_client(
        GetPlanningScene, "/get_planning_scene"
    )

    if not scene.wait_for_service(timeout_sec=5.0):
        raise RuntimeError("Planning scene unavailable.")

    request = GetPlanningScene.Request()
    request.components.components = 24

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
        approach_success = robot_executor.execute(
            names,
            points[0]["robot"],
            duration=10,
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

    print("Approach completed successfully.")

    print("\n=== COORDINATED DRY RUN ===")
    print("Trajectory points:", len(points))
    print("Duration:", points[-1]["time"], "simulation seconds")

    success = sync_executor.execute(trajectory)

    if not success:
        raise RuntimeError("Coordinated execution failed.")

    final_robot, final_table = read_states()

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

    print("COORDINATED DRY RUN COMPLETED SUCCESSFULLY.")

finally:
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
