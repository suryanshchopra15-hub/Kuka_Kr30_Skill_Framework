from pathlib import Path
import math
import csv

import matplotlib
matplotlib.use("Agg")

import matplotlib.pyplot as plt

from robot_skill_welding_cell.cylindrical_shell_path import (
    CylindricalShellPath,
)

path = CylindricalShellPath()
layers = path.generate()

output = Path(__file__).resolve().parents[1] / "results/v3"
output.mkdir(parents=True, exist_ok=True)

fig = plt.figure(figsize=(12, 9))
ax = fig.add_subplot(111, projection="3d")

for index, layer in enumerate(layers):

    x = [p[0] * 1000 for p in layer]
    y = [p[1] * 1000 for p in layer]
    z = [(p[2] - path.first_height) * 1000 for p in layer]

    ax.plot(
        x, y, z,
        marker=".",
        markersize=3,
        linewidth=1.5,
        label=f"Layer {index + 1}",
    )

ax.set_xlabel("X [mm]")
ax.set_ylabel("Y [mm]")
ax.set_zlabel("Height above substrate [mm]")

ax.set_title(
    "V3: Cylindrical Shell Additive Manufacturing\n"
    "10 Layers | 370 Waypoints | Radius 200 mm"
)

ax.set_box_aspect((1, 1, 0.45))
ax.view_init(elev=25, azim=-55)
ax.legend(loc="upper left", fontsize=8)

fig.text(
    0.5, 0.03,
    "Vertical scale exaggerated for visualization",
    ha="center",
)

fig.savefig(
    output / "cylindrical_shell_path.png",
    dpi=300,
    bbox_inches="tight",
)

fig.savefig(
    output / "cylindrical_shell_path.svg",
    bbox_inches="tight",
)

plt.close(fig)

with (output / "cylindrical_shell_waypoints.csv").open(
    "w", newline=""
) as file:

    writer = csv.writer(file)

    writer.writerow([
        "layer",
        "waypoint",
        "frame_id",
        "x_m",
        "y_m",
        "z_m",
        "layer_time_s",
    ])

    for i, layer in enumerate(layers):
        for j, point in enumerate(layer):

            time = (
                path.layer_duration
                * j / (len(layer) - 1)
            )

            writer.writerow([
                i + 1,
                j + 1,
                path.frame_id,
                *point,
                time,
            ])

print("=== V3 PATH GENERATION COMPLETE ===")
print("Layers:", len(layers))
print("Waypoints:", sum(map(len, layers)))
print("Radius [mm]:", path.radius * 1000)
print("Layer increment [mm]:", path.layer_height * 1000)
print("Path length [m]:", 2 * math.pi * path.radius * len(layers))
print("Output directory:", output)
