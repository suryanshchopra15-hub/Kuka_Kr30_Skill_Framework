import math
import csv
import sqlite3
import statistics
import rclpy

from pathlib import Path
from bisect import bisect_left
from rclpy.time import Time
from rclpy.clock import ClockType
from rclpy.duration import Duration
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException

START = 455.156
DURATION = 72.0

bag = Path("bags/coordinated_final_20261128_152429")

rclpy.init()

buffer = Buffer(cache_time=Duration(seconds=3600))
table_samples = {}

try:
    for db in sorted(bag.glob("*.db3")):
        with sqlite3.connect(str(db)) as conn:
            rows = conn.execute("""
                SELECT topics.name, messages.data
                FROM messages
                JOIN topics ON messages.topic_id = topics.id
                WHERE topics.name IN (
                    '/tf',
                    '/tf_static',
                    '/welding_cell/joint_states'
                )
                ORDER BY messages.timestamp
            """)

            for topic, data in rows:
                if topic == "/welding_cell/joint_states":
                    msg = deserialize_message(data, JointState)

                    t = (
                        msg.header.stamp.sec +
                        msg.header.stamp.nanosec / 1e9
                    )

                    index = msg.name.index("rotary_table_joint")
                    table_samples[t] = msg.position[index]

                else:
                    msg = deserialize_message(data, TFMessage)

                    for tf in msg.transforms:
                        if topic == "/tf_static":
                            buffer.set_transform_static(tf, "bag")
                        else:
                            buffer.set_transform(tf, "bag")

    times = sorted(table_samples)

    def raw_table(t):
        i = bisect_left(times, t)

        if i < len(times) and times[i] == t:
            return table_samples[t]

        if i == 0 or i == len(times):
            raise RuntimeError("Missing table state data.")

        a, b = times[i-1], times[i]
        f = (t-a)/(b-a)

        return (
            table_samples[a] +
            f * (table_samples[b]-table_samples[a])
        )

    print("=== RAW JOINT STATE TIMING ===")

    delays = []
    differences = []

    with open("results/coordinated_motion_analysis.csv") as f:
        for row in csv.DictReader(f):
            t = float(row["time_s"])

            if 1.0 <= t <= 71.0:
                actual = math.degrees(raw_table(START+t))
                expected = -1.25*t

                delays.append(
                    (actual-expected)/1.25 * 1000
                )

                differences.append(abs(
                    actual-float(row["table_angle_deg"])
                ))

    print("Raw table delay:",
          statistics.median(delays), "ms")

    print("Mean raw joint state vs TF difference:",
          statistics.mean(differences), "deg")

    def tcp_position(elapsed):
        stamp = Time(
            nanoseconds=round((START+elapsed)*1e9),
            clock_type=ClockType.ROS_TIME
        )

        return buffer.lookup_transform(
            "weld_seam", "tcp", stamp
        ).transform.translation

    initial = tcp_position(0.0)

    initial_angle = math.atan2(initial.y, initial.x)

    print("\n=== ENDPOINT SETTLING ANALYSIS ===")

    for t in (72.0, 72.2, 72.5, 73.0, 74.0):
        try:
            p = tcp_position(t)

            angle = math.atan2(p.y, p.x)
            delta = angle-initial_angle

            wrapped = math.atan2(
                math.sin(delta),
                math.cos(delta)
            )

            coverage = 360 + math.degrees(wrapped)

            table = math.degrees(raw_table(START+t))

            closure = math.sqrt(
                (p.x-initial.x)**2 +
                (p.y-initial.y)**2 +
                (p.z-initial.z)**2
            ) * 1000

            print(
                f"t={t:.1f}s | "
                f"coverage={coverage:.5f} deg | "
                f"table={table:.5f} deg | "
                f"closure_error={closure:.5f} mm"
            )

        except (TransformException, RuntimeError) as e:
            print(f"t={t}: Data unavailable: {e}")

finally:
    rclpy.shutdown()
