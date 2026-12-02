import math
import csv
import sqlite3
import sys
import rclpy

from pathlib import Path
from rclpy.duration import Duration
from rclpy.time import Time
from rclpy.clock import ClockType
from rclpy.serialization import deserialize_message
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException

bag = Path(sys.argv[1])

START = 158.902
DURATION = 72.0
RADIUS = 0.24
HEIGHT = 0.0
START_ANGLE = 3.0 * math.pi / 4.0
FRACTION = 0.75

databases = sorted(bag.glob("*.db3"))

if not databases:
    raise RuntimeError("No bag database found.")

rclpy.init()

buffer = Buffer(
    cache_time=Duration(seconds=3600)
)

dynamic_count = 0
static_count = 0

try:
    for db in databases:
        with sqlite3.connect(str(db)) as conn:
            rows = conn.execute("""
                SELECT topics.name, messages.data
                FROM messages
                JOIN topics ON messages.topic_id = topics.id
                WHERE topics.name IN ('/tf', '/tf_static')
                ORDER BY messages.timestamp
            """)

            for topic, data in rows:
                msg = deserialize_message(data, TFMessage)

                for transform in msg.transforms:
                    if topic == "/tf_static":
                        buffer.set_transform_static(
                            transform, "recorded_bag"
                        )
                        static_count += 1
                    else:
                        buffer.set_transform(
                            transform, "recorded_bag"
                        )
                        dynamic_count += 1

    print("Dynamic transforms:", dynamic_count)
    print("Static transforms:", static_count)

    def wrap(angle):
        return math.atan2(
            math.sin(angle), math.cos(angle)
        )

    rows = []
    missing = 0
    accumulated = 0.0
    previous_angle = None

    for i in range(361):
        elapsed = DURATION * i / 360

        stamp = Time(
            nanoseconds=round((START + elapsed) * 1e9),
            clock_type=ClockType.ROS_TIME,
        )

        try:
            tf = buffer.lookup_transform(
                "weld_seam", "tcp", stamp
            )

            table_tf = buffer.lookup_transform(
                "world", "weld_seam", stamp
            )

            torch_tf = buffer.lookup_transform(
                "weld_seam", "welding_torch", stamp
            )

        except TransformException:
            missing += 1
            continue

        p = tf.transform.translation
        q = table_tf.transform.rotation

        radius = math.hypot(p.x, p.y)
        angle = math.atan2(p.y, p.x)

        expected_angle = (
            START_ANGLE +
            2 * math.pi * elapsed / DURATION
        )

        expected_table = (
            -FRACTION * (expected_angle - START_ANGLE)
        )

        table_angle = math.atan2(
            2 * (q.w*q.z + q.x*q.y),
            1 - 2 * (q.y*q.y + q.z*q.z)
        )

        table_angle = (
            expected_table +
            wrap(table_angle - expected_table)
        )

        if previous_angle is not None:
            accumulated += wrap(angle - previous_angle)

        previous_angle = angle

        expected_x = RADIUS * math.cos(expected_angle)
        expected_y = RADIUS * math.sin(expected_angle)

        error_3d = math.sqrt(
            (p.x - expected_x)**2
            + (p.y - expected_y)**2
            + (p.z - HEIGHT)**2
        )

        torch = torch_tf.transform.translation

        dx = p.x - torch.x
        dy = p.y - torch.y
        dz = p.z - torch.z

        norm = math.sqrt(dx*dx + dy*dy + dz*dz)

        cosine = -(dx*p.x + dy*p.y)/(norm*radius)

        orientation_error = math.degrees(
            math.acos(max(-1.0, min(1.0, cosine)))
        )

        rows.append({
            "time_s": elapsed,
            "orientation_error_deg": orientation_error,
            "tcp_x_m": p.x,
            "tcp_y_m": p.y,
            "tcp_z_m": p.z,
            "radius_m": radius,
            "radial_error_mm": (radius - RADIUS)*1000,
            "height_error_mm": (p.z - HEIGHT)*1000,
            "tracking_error_mm": error_3d*1000,
            "relative_angle_deg": math.degrees(accumulated),
            "phase_error_deg": math.degrees(
                wrap(angle - expected_angle)
            ),
            "table_angle_deg": math.degrees(table_angle),
            "table_error_deg": math.degrees(
                wrap(table_angle - expected_table)
            ),
        })

    if len(rows) != 361:
        raise RuntimeError("Insufficient synchronized TF data.")

    def rmse(key):
        return math.sqrt(
            sum(row[key]**2 for row in rows) / len(rows)
        )

    print("\n=== EXPERIMENTAL RESULTS ===")

    print("Valid samples:", len(rows), "/ 361")
    print("Missing samples:", missing)

    print(
        "Measured time range:",
        rows[0]["time_s"],
        rows[-1]["time_s"],
    )

    print(
        "Measured relative coverage:",
        math.degrees(accumulated), "deg"
    )

    print(
        "Mean TCP radius:",
        sum(r["radius_m"] for r in rows) / len(rows),
        "m"
    )

    for key in (
        "radial_error_mm",
        "height_error_mm",
        "tracking_error_mm",
        "phase_error_deg",
        "table_error_deg",
        "orientation_error_deg",
    ):
        print(key, "RMSE:", rmse(key))
        print(
            key, "maximum absolute error:",
            max(abs(r[key]) for r in rows)
        )

    output = Path("results") / "v2_integrated_welding_analysis.csv"

    with output.open("w", newline="") as f:
        writer = csv.DictWriter(
            f, fieldnames=rows[0].keys()
        )
        writer.writeheader()
        writer.writerows(rows)

    print("\nResults saved:", output)

    if missing:
        print(
            "WARNING: Incomplete TF coverage. "
            "Interpret results over available samples only."
        )

finally:
    rclpy.shutdown()
