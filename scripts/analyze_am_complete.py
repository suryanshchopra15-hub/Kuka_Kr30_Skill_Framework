import math
import json
import csv
import sqlite3
import numpy as np

from pathlib import Path
from rclpy.time import Time
from rclpy.duration import Duration
from rclpy.serialization import deserialize_message
from tf2_ros import Buffer
from tf2_msgs.msg import TFMessage
from sensor_msgs.msg import JointState

ROOT = Path.home() / "ros2_ws_v3"

BAG = ROOT / (
    "bags/v3_complete_am_20261204_202128/"
    "v3_complete_am_20261204_202128_0.db3"
)

PLAN = ROOT / (
    "results/v3/"
    "validated_am_complete_continuous_20261204_000924.json"
)

plan = json.loads(PLAN.read_text())

STARTS = {
    1: 347.285,
    2: 417.344,
    3: 487.403,
    4: 557.443,
    5: 627.484,
    6: 697.525,
    7: 767.564,
    8: 837.604,
    9: 907.645,
    10: 977.704,
}
RADIUS = plan["radius"]

buffer = Buffer(cache_time=Duration(seconds=2000))

table_samples = {}
dynamic_count = 0
static_count = 0

with sqlite3.connect(
    f"file:{BAG}?mode=ro", uri=True
) as conn:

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
                msg.header.stamp.sec
                + msg.header.stamp.nanosec / 1e9
            )

            index = msg.name.index("rotary_table_joint")
            table_samples[t] = msg.position[index]

        else:

            msg = deserialize_message(data, TFMessage)

            for transform in msg.transforms:

                if topic == "/tf_static":
                    buffer.set_transform_static(
                        transform, "bag"
                    )
                    static_count += 1
                else:
                    buffer.set_transform(
                        transform, "bag"
                    )
                    dynamic_count += 1

print("Dynamic transforms:", dynamic_count)
print("Static transforms:", static_count)

table_times = np.array(sorted(table_samples))
table_positions = np.array([
    table_samples[t] for t in table_times
])

results = []

def rmse(values):
    return float(np.sqrt(np.mean(np.square(values))))

for layer, start in STARTS.items():

    points = [
        p for p in plan["points"]
        if p["layer"] == layer
    ]

    times = np.array([p["time"] for p in points])
    times -= times[0]

    duration = times[-1]

    angles = np.array([
        p["material_angle"] for p in points
    ])

    tables = np.array([
        p["table"] for p in points
    ])

    height = points[0]["height"] - 0.920

    samples = np.r_[
        np.arange(0, duration, 0.2),
        duration
    ]

    layer_rows = []

    for t in samples:

        stamp = start + t

        transform = buffer.lookup_transform(
            "weld_seam",
            "tcp",
            Time(nanoseconds=round(stamp * 1e9)),
        ).transform

        p = transform.translation
        q = transform.rotation

        alpha = np.interp(t, times, angles)

        target = (
            RADIUS * math.cos(alpha),
            RADIUS * math.sin(alpha),
            height,
        )

        radial_error = (
            math.hypot(p.x, p.y) - RADIUS
        ) * 1000

        height_error = (p.z - height) * 1000

        cartesian_error = math.dist(
            (p.x, p.y, p.z), target
        ) * 1000

        actual_angle = math.atan2(p.y, p.x)

        phase_error = math.degrees(
            math.atan2(
                math.sin(actual_angle-alpha),
                math.cos(actual_angle-alpha),
            )
        )

        axis_z = 1 - 2 * (q.x*q.x + q.y*q.y)

        orientation_error = math.degrees(
            math.acos(
                max(-1.0, min(1.0, -axis_z))
            )
        )

        index = np.searchsorted(table_times, stamp)

        if index == 0 or index >= len(table_times):
            raise RuntimeError("Missing table state coverage.")

        gap = table_times[index] - table_times[index-1]

        if gap > 0.1:
            raise RuntimeError(
                f"Table sample gap too large: {gap}"
            )

        actual_table = np.interp(
            stamp, table_times, table_positions
        )

        expected_table = np.interp(
            t, times, tables
        )

        table_error = math.degrees(
            actual_table - expected_table
        )

        row = [
            layer, t, p.x, p.y, p.z,
            radial_error, height_error,
            cartesian_error, phase_error,
            orientation_error, table_error,
            actual_angle,
        ]

        if not all(map(math.isfinite, row)):
            raise RuntimeError("Nonfinite tracking data.")

        layer_rows.append(row)

    a = np.array(layer_rows)

    coverage = math.degrees(
        np.unwrap(a[:, 11])[-1]
        - np.unwrap(a[:, 11])[0]
    )

    geometric = np.hypot(a[:, 5], a[:, 6])

    print(f"\n=== LAYER {layer} RESULTS ===")
    print("Samples:", len(a))
    print("Angular coverage [deg]:", coverage)
    print("Radial RMSE [mm]:", rmse(a[:, 5]))
    print("Height RMSE [mm]:", rmse(a[:, 6]))
    print("Geometric RMSE [mm]:", rmse(geometric))
    print("Cartesian RMSE [mm]:", rmse(a[:, 7]))
    print("Phase RMSE [deg]:", rmse(a[:, 8]))
    print("Torch axis RMSE [deg]:", rmse(a[:, 9]))
    print("Max torch axis error [deg]:", max(a[:, 9]))
    print("Table RMSE [deg]:", rmse(a[:, 10]))
    print("Max Cartesian error [mm]:", max(a[:, 7]))

    results.extend(layer_rows)

output = ROOT / (
    "results/v3/complete_am_tracking.csv"
)

with output.open("x", newline="") as file:

    writer = csv.writer(file, lineterminator="\n")

    writer.writerow([
        "layer", "time_s",
        "tcp_x_m", "tcp_y_m", "tcp_z_m",
        "radial_error_mm",
        "height_error_mm",
        "cartesian_error_mm",
        "phase_error_deg",
        "torch_axis_error_deg",
        "table_error_deg",
        "actual_angle_rad",
    ])

    writer.writerows(results)

print("\nSaved:", output)
print("TEN-LAYER TRACKING ANALYSIS COMPLETE.")


a = np.array(results)

print("\n=== COMPLETE AM RESULTS ===")

print("Total samples:", len(a))

print("Radial RMSE [mm]:", rmse(a[:, 5]))

print("Height RMSE [mm]:", rmse(a[:, 6]))

print(
    "Geometric RMSE [mm]:",
    rmse(np.hypot(a[:, 5], a[:, 6]))
)

print("Cartesian RMSE [mm]:", rmse(a[:, 7]))

print("Phase RMSE [deg]:", rmse(a[:, 8]))

print("Torch axis RMSE [deg]:", rmse(a[:, 9]))

print("Table RMSE [deg]:", rmse(a[:, 10]))

print(
    "Maximum geometric error [mm]:",
    np.max(np.hypot(a[:, 5], a[:, 6]))
)

print(
    "Maximum Cartesian error [mm]:",
    np.max(a[:, 7])
)

print(
    "Maximum torch axis error [deg]:",
    np.max(a[:, 9])
)

