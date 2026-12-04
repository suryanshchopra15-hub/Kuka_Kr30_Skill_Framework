from pathlib import Path
import numpy as np
import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
import csv

ROOT = Path.home() / "ros2_ws_v3"
OUT = ROOT / "results/v3/final_figures"
OUT.mkdir(parents=True, exist_ok=True)

data = np.genfromtxt(
    ROOT / "results/v3/complete_am_tracking.csv",
    delimiter=",",
    names=True
)

assert len(data) == 3160

layers = range(1, 11)
groups = [data[data["layer"] == i] for i in layers]

assert all(len(g) == 316 for g in groups)

def rmse(a):
    return np.sqrt(np.mean(a**2))

def save(fig, name):
    fig.tight_layout()
    for ext in ["png", "svg"]:
        fig.savefig(
            OUT / f"{name}.{ext}",
            dpi=300,
            bbox_inches="tight"
        )
    plt.close(fig)

radial = [
    rmse(g["radial_error_mm"]) for g in groups
]

height = [
    rmse(g["height_error_mm"]) for g in groups
]

geometric = [
    rmse(np.hypot(
        g["radial_error_mm"],
        g["height_error_mm"]
    ))
    for g in groups
]

cartesian = [
    rmse(g["cartesian_error_mm"]) for g in groups
]

# Figure 1: Measured 3D cylindrical toolpath

fig = plt.figure(figsize=(9, 7))
ax = fig.add_subplot(111, projection="3d")

for i, g in enumerate(groups, 1):
    ax.plot(
        g["tcp_x_m"] * 1000,
        g["tcp_y_m"] * 1000,
        g["tcp_z_m"] * 1000,
        label=f"Layer {i}"
    )

ax.set_xlabel("X [mm]")
ax.set_ylabel("Y [mm]")
ax.set_zlabel("Z [mm]")
ax.set_title("Measured ten-layer AM toolpath")
ax.set_box_aspect((1, 1, 0.35))
ax.legend(fontsize=8, loc="upper left")

save(fig, "01_measured_3d_toolpath")

# Figure 2: Geometric tracking errors

fig, ax = plt.subplots(figsize=(9, 5))

ax.plot(layers, radial, "o-", label="Radial RMSE")
ax.plot(layers, height, "s-", label="Height RMSE")
ax.plot(layers, geometric, "^-", label="Geometric RMSE")

ax.set_xlabel("Layer")
ax.set_ylabel("RMSE [mm]")
ax.set_title("Geometric tracking accuracy")
ax.set_xticks(list(layers))
ax.set_ylim(bottom=0)
ax.grid(alpha=0.25)
ax.legend()

save(fig, "02_geometric_tracking_rmse")

# Figure 3: Cartesian tracking errors

fig, ax = plt.subplots(figsize=(10, 5))

for i, g in enumerate(groups, 1):
    ax.plot(
        g["time_s"],
        g["cartesian_error_mm"],
        label=f"Layer {i}",
        alpha=0.8
    )

ax.set_xlabel("Layer time [s]")
ax.set_ylabel("Cartesian error [mm]")
ax.set_title("Time-dependent Cartesian tracking")
ax.grid(alpha=0.25)
ax.legend(ncol=2, fontsize=8)

save(fig, "03_cartesian_tracking_error")

# Figure 4: Angular phase errors

fig, ax = plt.subplots(figsize=(10, 5))

for i, g in enumerate(groups, 1):
    ax.plot(
        g["time_s"],
        g["phase_error_deg"],
        label=f"Layer {i}",
        alpha=0.8
    )

ax.set_xlabel("Layer time [s]")
ax.set_ylabel("Phase error [deg]")
ax.set_title("Alternating deposition direction")
ax.grid(alpha=0.25)
ax.legend(ncol=2, fontsize=8)

save(fig, "04_angular_phase_error")

# Figure 5: Rotary table tracking

fig, ax = plt.subplots(figsize=(10, 5))

for i, g in enumerate(groups, 1):
    ax.plot(
        g["time_s"],
        g["table_error_deg"],
        label=f"Layer {i}",
        alpha=0.8
    )

ax.set_xlabel("Layer time [s]")
ax.set_ylabel("Table error [deg]")
ax.set_title("Rotary table tracking")
ax.grid(alpha=0.25)
ax.legend(ncol=2, fontsize=8)

save(fig, "05_rotary_table_tracking")

# Figure 6: Torch axis orientation

fig, ax = plt.subplots(figsize=(9, 5))

orientation = [
    rmse(g["torch_axis_error_deg"])
    for g in groups
]

ax.bar(list(layers), orientation)
ax.set_xlabel("Layer")
ax.set_ylabel("Torch axis RMSE [deg]")
ax.set_title("Torch orientation accuracy")
ax.set_xticks(list(layers))
ax.grid(axis="y", alpha=0.25)

save(fig, "06_torch_orientation")

# Figure 7: Comparison with previous experiments

fig, ax = plt.subplots(figsize=(9, 5))

names = [
    "V1 circular",
    "V2 axial",
    "V3 dry run",
    "V3 full AM"
]

values = [
    0.14495642057,
    0.358633,
    0.0398415,
    rmse(np.hypot(
        data["radial_error_mm"],
        data["height_error_mm"]
    ))
]

bars = ax.bar(names, values)

for bar, value in zip(bars, values):
    ax.text(
        bar.get_x() + bar.get_width()/2,
        value + 0.005,
        f"{value:.5f}",
        ha="center"
    )

ax.set_ylim(0, 0.42)
ax.set_ylabel("Geometric RMSE [mm]")
ax.set_title("Comparison of simulation experiments")
ax.grid(axis="y", alpha=0.25)

save(fig, "07_experiment_comparison")

# Export layer-by-layer scientific results

with (OUT / "layer_summary.csv").open("w") as f:

    writer = csv.writer(f)

    writer.writerow([
        "layer",
        "samples",
        "radial_rmse_mm",
        "height_rmse_mm",
        "geometric_rmse_mm",
        "cartesian_rmse_mm",
        "phase_rmse_deg",
        "table_rmse_deg",
        "torch_axis_rmse_deg",
        "signed_coverage_deg"
    ])

    for i, g in enumerate(groups):

        angles = np.unwrap(g["actual_angle_rad"])

        writer.writerow([
            i+1,
            len(g),
            radial[i],
            height[i],
            geometric[i],
            cartesian[i],
            rmse(g["phase_error_deg"]),
            rmse(g["table_error_deg"]),
            orientation[i],
            np.degrees(angles[-1]-angles[0])
        ])

print("7 scientific figures generated.")
print("PNG and SVG formats saved.")
print("Layer summary CSV saved.")
print("Output directory:", OUT)
