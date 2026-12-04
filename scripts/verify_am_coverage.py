import csv
import math
import sqlite3
import numpy as np

from pathlib import Path
from rclpy.time import Time
from rclpy.duration import Duration
from rclpy.serialization import deserialize_message
from tf2_ros import Buffer
from tf2_msgs.msg import TFMessage

ROOT = Path.home() / "ros2_ws_v3"

BAG = ROOT / (
    "bags/v3_complete_am_20261204_202128/"
    "v3_complete_am_20261204_202128_0.db3"
)

# Layer, welding ON, trajectory start,
# welding OFF, endpoint settled.

TIMES = [
    (1, 345.285, 347.285, 410.161, 410.660),
    (2, 415.344, 417.344, 480.205, 480.701),
    (3, 485.403, 487.403, 550.259, 550.741),
    (4, 555.443, 557.443, 620.320, 620.781),
    (5, 625.484, 627.484, 690.334, 690.841),
    (6, 695.525, 697.525, 760.402, 760.881),
    (7, 765.564, 767.564, 830.448, 830.921),
    (8, 835.604, 837.604, 900.459, 900.961),
    (9, 905.645, 907.645, 970.498, 971.001),
    (10, 975.704, 977.704, 1040.569, 1041.061),
]

buffer = Buffer(
    cache_time=Duration(seconds=2000)
)

with sqlite3.connect(
    f"file:{BAG}?mode=ro", uri=True
) as conn:

    rows = conn.execute("""
        SELECT topics.name, messages.data
        FROM messages
        JOIN topics ON messages.topic_id = topics.id
        WHERE topics.name IN ('/tf', '/tf_static')
        ORDER BY messages.timestamp
    """)

    for topic, data in rows:

        msg = deserialize_message(data, TFMessage)

        for tf in msg.transforms:

            if topic == "/tf_static":
                buffer.set_transform_static(tf, "bag")
            else:
                buffer.set_transform(tf, "bag")

def position(t):

    tf = buffer.lookup_transform(
        "weld_seam",
        "tcp",
        Time(nanoseconds=round(t * 1e9))
    ).transform.translation

    return np.array([tf.x, tf.y, tf.z])

def coverage(start, end):

    stamps = np.r_[
        np.arange(start, end, 0.2),
        end
    ]

    points = np.array([
        position(t) for t in stamps
    ])

    angles = np.unwrap(
        np.arctan2(points[:, 1], points[:, 0])
    )

    result = math.degrees(
        angles[-1] - angles[0]
    )

    if not math.isfinite(result):
        raise RuntimeError("Invalid coverage")

    return result

duration = 2 * math.pi * 0.2 / 0.020

results = []

for layer, on, start, off, settled in TIMES:

    nominal = coverage(start, start + duration)

    active = coverage(on, off)

    final = coverage(start, settled)

    remaining_deg = max(0, 360 - abs(active))

    remaining_mm = (
        200 * math.radians(remaining_deg)
    )

    print(f"\nLAYER {layer}")
    print(f"Nominal coverage: {nominal:.6f} deg")
    print(f"Welding-active coverage: {active:.6f} deg")
    print(f"Settled coverage: {final:.6f} deg")
    print(f"Remaining angular gap: {remaining_deg:.6f} deg")
    print(f"Equivalent arc gap: {remaining_mm:.6f} mm")

    results.append([
        layer,
        nominal,
        active,
        final,
        remaining_deg,
        remaining_mm,
        start - on,
        off - (start + duration)
    ])

output = ROOT / "results/v3/am_coverage_verification.csv"

with output.open("x", newline="") as f:

    writer = csv.writer(f)

    writer.writerow([
        "layer",
        "nominal_coverage_deg",
        "welding_active_coverage_deg",
        "settled_coverage_deg",
        "remaining_angular_gap_deg",
        "equivalent_arc_gap_mm",
        "welding_start_lead_s",
        "welding_end_offset_s"
    ])

    writer.writerows(results)

print("\nSaved:", output)
print("COVERAGE VERIFICATION COMPLETE.")
