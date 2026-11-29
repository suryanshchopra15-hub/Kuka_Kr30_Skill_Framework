import math
import time
import rclpy

from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState

from robot_skill_planner.planning.ik_solver import IKSolver
from robot_skill_planner.planning.transform_utils import TransformUtils

rclpy.init()

node = Node(
    "radial_welding_ik_test",
    parameter_overrides=[
        Parameter("use_sim_time", value=True)
    ],
)

names = [f"joint_{i}" for i in range(1, 7)]
states = {}

def callback(msg):
    states.update(zip(msg.name, msg.position))

node.create_subscription(
    JointState,
    "/joint_states",
    callback,
    qos_profile_sensor_data
)

try:
    ik = IKSolver(node)
    tf = TransformUtils(node)

    probe = PoseStamped()
    probe.header.frame_id = "world"
    probe.pose.orientation.w = 1.0

    deadline = time.monotonic() + 30.0

    while True:
        rclpy.spin_once(node, timeout_sec=0.1)

        try:
            tf.transform_pose(
                probe, "base_link", timeout_sec=0.1
            )

            if all(n in states for n in names):
                break

        except RuntimeError:
            pass

        if time.monotonic() > deadline:
            raise RuntimeError("TF or joint states unavailable.")

    initial = [states[n] for n in names]

    lower = list(map(math.radians,
        [-185, -175, -120, -180, -125, -350]))

    upper = list(map(math.radians,
        [185, 60, 165, 180, 125, 350]))

    print("\n=== RADIAL WELDING IK EXPERIMENTS ===")

    for k in (0.25, 0.50, 0.75, 1.00):

        print(f"\nTable allocation: {k*100:.0f}%")

        span = 2 * math.pi * (1-k)
        start = math.pi - span/2

        seed = initial.copy()
        solutions = []
        failure = None

        for i in range(37):

            alpha = 2 * math.pi * i/36
            theta = -k * alpha

            phi = start + alpha + theta

            pose = PoseStamped()
            pose.header.frame_id = "world"

            pose.pose.position.x = 1.60 + 0.24*math.cos(phi)
            pose.pose.position.y = 0.24*math.sin(phi)
            pose.pose.position.z = 0.92

            # Rz(phi) * Ry(-pi/2)
            # Torch positive Z axis points radially inward.

            s = math.sqrt(0.5)
            c = math.cos(phi/2)
            h = math.sin(phi/2)

            pose.pose.orientation.x = s*h
            pose.pose.orientation.y = -s*c
            pose.pose.orientation.z = s*h
            pose.pose.orientation.w = s*c

            pose = tf.transform_pose(
                pose, "base_link", timeout_sec=2.0
            )

            p = pose.pose.position
            q = pose.pose.orientation

            try:
                result = ik.compute_ik(
                    p.x, p.y, p.z,
                    q.x, q.y, q.z, q.w,
                    target_link="tcp",
                    seed_joint_names=names,
                    seed_joint_positions=seed,
                )

            except RuntimeError as e:
                failure = str(e)
                break

            if result is None:
                failure = "IK solution unavailable"
                break

            mapping = dict(zip(result[0], result[1]))
            seed = [mapping[n] for n in names]

            if not all(
                lo <= v <= hi
                for lo, v, hi in zip(lower, seed, upper)
            ):
                failure = "Joint position limit exceeded"
                break

            solutions.append(seed.copy())

        print("IK solutions:", len(solutions), "/ 37")

        if failure is not None:
            print("Failure:", failure)
            print("Failed point:", len(solutions)+1)

        if len(solutions) > 1:

            for j, name in enumerate(names):

                steps = [
                    abs(b[j]-a[j])
                    for a, b in zip(
                        solutions, solutions[1:]
                    )
                ]

                print(
                    f"{name}: "
                    f"max_step={max(steps):.6f} rad"
                )

            maximum = max(
                abs(x-y)
                for a, b in zip(solutions, solutions[1:])
                for x, y in zip(a, b)
            )

            print("Overall maximum step:", maximum, "rad")

        print("Robot angular travel:", math.degrees(span))
        print("Table rotation:", -360*k)

        if len(solutions) == 37:
            print("KINEMATIC FEASIBILITY PASSED")
        else:
            print("KINEMATIC FEASIBILITY FAILED")

    print("\nAll experiments finished.")
    print("No robot motion commanded.")

finally:
    node.destroy_node()
    rclpy.shutdown()
