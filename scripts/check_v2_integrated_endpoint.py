import json
import math
import sqlite3

from pathlib import Path
from bisect import bisect_left

from rclpy.serialization import deserialize_message
from sensor_msgs.msg import JointState

START = 158.902
DURATION = 72.0

bag = Path(
    "bags/v2_integrated_welding_20261202_193753"
)

data = json.loads(Path(
    "results/validated_radial_planned_20261202_193518.json"
).read_text())

names = data["joint_names"]

target_robot = data["points"][-1]["robot"]
target_table = data["points"][-1]["table"]

topics = (
    "/joint_states",
    "/welding_cell/joint_states"
)

samples = {topic: {} for topic in topics}

for db in sorted(bag.glob("*.db3")):

    with sqlite3.connect(str(db)) as conn:

        rows = conn.execute("""
            SELECT topics.name, messages.data
            FROM messages
            JOIN topics ON messageS.topic_id = topics.id
            WHERE topics.name IN (
                '/joint_states',
                '/welding_cell/joint_states'
            )
            ORDER BY messages.timestamp
        """)

        for topic, raw in rows:

            msg = deserialize_message(raw, JointState)

            t = (
                msg.header.stamp.sec +
                msg.header.stamp.nanosec / 1e9
            )

            state = dict(zip(msg.name, msg.position))

            required = (
                names if topic == "/joint_states"
                else ["rotary_table_joint"]
            )

            if not all(n in state for n in required):
                continue

            q = [state[n] for n in required]

            if not all(math.isfinite(v) for v in q):
                continue

            samples[topic][t] = q

times = {
    topic: sorted(samples[topic])
    for topic in topics
}

def interpolate(topic, t):

    ts = times[topic]
    i = bisect_left(ts, t)

    if i < len(ts) and ts[i] == t:
        return samples[topic][t]

    if i == 0 or i == len(ts):
        raise RuntimeError("Timestamp unavailable")

    a, b = ts[i-1], ts[i]

    if b-a > 0.1:
        raise RuntimeError("Joint state sampling gap")

    f = (t-a)/(b-a)

    return [
        x + f*(y-x)
        for x,y in zip(
            samples[topic][a],
            samples[topic][b]
        )
    ]

print("=== ENDPOINT SETTLING ===")

for offset in (0, 0.2, 0.5, 1.0, 2.0, 3.0):

    t = START + DURATION + offset

    try:
        robot = interpolate("/joint_states", t)

        table = interpolate(
            "/welding_cell/joint_states", t
        )[0]

        robot_error = max(
            abs(a-b) for a,b in
            zip(robot, target_robot)
        )

        table_error = abs(table-target_table)

        passed = (
            robot_error <= 0.01
            and table_error <= 0.01
        )

        print(f"\nAfter {offset:.1f} seconds:")

        print(
            f"Robot error: {robot_error:.9f} rad"
        )

        print(
            f"Table error: {table_error:.9f} rad"
        )

        print(
            f"Table angle: {math.degrees(table):.6f} deg"
        )

        print(
            "Tolerance:", "PASSED" if passed else "FAILED"
        )

    except RuntimeError as e:
        print(f"After {offset}s: {e}")
