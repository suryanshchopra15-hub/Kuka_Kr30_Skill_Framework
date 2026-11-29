import json
import math
import time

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

from rclpy.executors import SingleThreadedExecutor
from robot_skill_welding_cell.welding_state import WeldingState


def load_validated_plan(plan_path):
    """Load the selected simulation experiment, not an arbitrary weld plan."""
    data = json.loads(Path(plan_path).expanduser().read_text())
    names = data["joint_names"]
    points = data["points"]
    approach = data["approach_points"]
    if names != [f"joint_{i}" for i in range(1, 7)]:
        raise ValueError("Unexpected joint order.")
    if data.get("orientation_mode") != "radial_inward":
        raise ValueError("Radial trajectory required.")
    if data.get("approach_planner") != "ompl":
        raise ValueError("Validated OMPL approach required.")
    for key, expected in (
        ("radius", 0.24), ("height", 0.92),
        ("table_motion_fraction", 0.75),
        ("start_angle_rad", 3 * math.pi / 4),
    ):
        value = float(data[key])
        if not math.isfinite(value) or abs(value - expected) > 1e-8:
            raise ValueError(f"Unexpected {key}: {value}")
    if len(points) != 37 or len(approach) < 2:
        raise ValueError("Invalid trajectory size.")

    lower = [math.radians(v) for v in [-185,-175,-120,-180,-125,-350]]
    upper = [math.radians(v) for v in [185,60,165,180,125,350]]
    def validate_q(q):
        if len(q) != 6 or not all(
            math.isfinite(v) and lo <= v <= hi
            for v, lo, hi in zip(q, lower, upper)
        ):
            raise ValueError("Invalid robot joint positions.")

    validate_q(data["initial_robot"])
    for seq in (approach, points):
        previous = -1.0
        for p in seq:
            t = p["time"]
            if not math.isfinite(t) or t < 0 or t <= previous:
                raise ValueError("Invalid waypoint time.")
            validate_q(p["robot"])
            previous = t
        if abs(seq[0]["time"]) > 1e-8:
            raise ValueError("Trajectory must start at zero time.")
        for a,b in zip(seq,seq[1:]):
            dt = b["time"] - a["time"]
            limits = (0.15,)*6 if seq is approach else tuple(
                math.radians(v) for v in (180,165,180,250,250,360)
            )
            if any(abs(x-y)/dt > limit+1e-7
                   for x,y,limit in zip(a["robot"],b["robot"],limits)):
                raise ValueError("Segment average velocity limit exceeded.")
    for i,p in enumerate(points):
        if not math.isfinite(p["table"]) or abs(
            p["table"] + 1.5 * math.pi * i/36
        ) > 1e-7 or abs(p["time"]-2*i)>1e-7:
            raise ValueError("Unexpected table trajectory or timing.")
    for a,b in ((approach[0]["robot"],data["initial_robot"]),
                (approach[-1]["robot"],points[0]["robot"])):
        if max(abs(x-y) for x,y in zip(a,b)) > 1e-7:
            raise ValueError("Approach endpoints do not match.")
    return data


def run_validated_radial_motion(plan_path, welding_process, *,
                                plan_only=False, welding_enabled=False):
    """Execute one validated simulated radial plan using an isolated ROS node."""
    if type(plan_only) is not bool or type(welding_enabled) is not bool:
        raise ValueError("plan_only and welding_enabled must be booleans.")
    data = load_validated_plan(plan_path)
    names = data["joint_names"]
    points = data["points"]
    approach_points = data["approach_points"]
    if welding_process.state != WeldingState.OFF:
        raise RuntimeError("Welding process must be OFF before a radial task.")

    node = Node(
        "validated_radial_skill_executor",
        parameter_overrides=[Parameter("use_sim_time", value=True)],
    )
    callback_executor = SingleThreadedExecutor(context=node.context)
    callback_executor.add_node(node)
    welding_started = False
    try:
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


        def maximum_error(a, b):
            return max(abs(x - y) for x, y in zip(a, b))


        def wait_for_final_settling(target_robot=None, target_table=None, tolerance=0.01):

            if target_robot is None:
                target_robot = points[-1]["robot"]

            if target_table is None:
                target_table = points[-1]["table"]


            print("\n=== FINAL ENDPOINT SETTLING ===")

            from collections import Counter

            diagnostic_counts = Counter()

            stable_duration_ns = 200000000
            deadline = time.monotonic() + 30.0

            stable_samples = 0
            stable_since = None

            last_robot_stamp = 0
            last_table_stamp = 0
            last_sample = None

            start_ns = node.get_clock().now().nanoseconds

            while time.monotonic() < deadline:

                callback_executor.spin_once(timeout_sec=0.1)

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


        print("\n=== PRE-EXECUTION CHECKS ===")

        scene = node.create_client(
            GetPlanningScene, "/get_planning_scene"
        )

        if not scene.wait_for_service(timeout_sec=5.0):
            raise RuntimeError("Planning scene unavailable.")

        request = GetPlanningScene.Request()
        request.components.components = 152

        future = scene.call_async(request)

        callback_executor.spin_until_future_complete(future, timeout_sec=10.0)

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

        current_robot, current_table = wait_for_final_settling(
            target_robot=data["initial_robot"],
            target_table=points[0]["table"],
            tolerance=0.003,
        )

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
        print("Welding remains OFF during validation and approach.")

        validity = node.create_client(GetStateValidity, "/check_state_validity")
        if not validity.wait_for_service(timeout_sec=10):
            raise RuntimeError("Collision service unavailable.")

        def check_configuration(q):
            req = GetStateValidity.Request()
            req.group_name = ""
            req.robot_state.is_diff = True
            req.robot_state.joint_state.name = names
            req.robot_state.joint_state.position = q
            future = validity.call_async(req)
            callback_executor.spin_until_future_complete(future, timeout_sec=10.0)
            if not future.done() or future.result() is None:
                raise RuntimeError("Collision response unavailable.")
            if not future.result().valid:
                raise RuntimeError(f"Invalid configuration: {future.result().contacts}")

        def check_segment(a,b):
            count = max(1, math.ceil(maximum_error(a,b)/0.02))
            for i in range(count+1):
                check_configuration([x+(y-x)*i/count for x,y in zip(a,b)])

        print("Rechecking approach and seam in the current planning scene...")
        check_segment(current_robot, approach_points[0]["robot"])
        for sequence in (approach_points, points):
            for a,b in zip(sequence,sequence[1:]):
                check_segment(a["robot"], b["robot"])
        print("Sampled collision revalidation passed.")

        # Recheck actual home state after the service calls.
        current_robot, current_table = wait_for_final_settling(
            target_robot=data["initial_robot"],
            target_table=points[0]["table"],
            tolerance=0.003,
        )
        check_segment(current_robot, approach_points[0]["robot"])

        if plan_only:
            node.get_logger().info(
                "RADIAL PLAN ONLY PASSED. No motion or welding commanded."
            )
            return True

        robot_executor = TrajectoryExecutor(node)
        sync_executor = SynchronizedTrajectoryExecutor(node)
        robot_executor.set_callback_executor(callback_executor)
        sync_executor.set_callback_executor(callback_executor)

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

        print("Checking robot settling...")
        current_robot, current_table = wait_for_final_settling(
            target_robot=points[0]["robot"],
            target_table=points[0]["table"],
            tolerance=0.003,
        )

        check_segment(current_robot, points[0]["robot"])

        print("Approach configuration collision check passed.")
        print("Approach completed successfully.")

        print("\n=== COORDINATED RADIAL SKILL ===")
        print("Trajectory points:", len(points))
        print("Duration:", points[-1]["time"], "simulation seconds")

        if welding_enabled:
            if not welding_process.welding_on():
                raise RuntimeError("Simulated welding activation failed.")
            welding_started = True
            node.get_logger().info(
                f"SIMULATED WELDING ON at {node.get_clock().now().nanoseconds/1e9:.6f} s"
            )

        try:
            success = sync_executor.execute(trajectory)
        finally:
            if welding_started:
                if not welding_process.welding_off():
                    raise RuntimeError("Simulated welding deactivation failed.")
                node.get_logger().info(
                    f"SIMULATED WELDING OFF at {node.get_clock().now().nanoseconds/1e9:.6f} s"
                )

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

        node.get_logger().info("INTEGRATED RADIAL SKILL COMPLETED SUCCESSFULLY.")
        return True

    except BaseException:
        if welding_started:
            welding_process.fault()
            node.get_logger().error("Simulated welding process entered FAULT.")
        raise
    finally:
        callback_executor.remove_node(node)
        callback_executor.shutdown()
        node.destroy_node()
