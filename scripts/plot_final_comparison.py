import csv
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")

import matplotlib.pyplot as plt
import numpy as np

folder = Path("results/final_figures")
folder.mkdir(parents=True, exist_ok=True)

experiments = {
    "Elevated (25%)": {
        "file": "results/coordinated_motion_analysis.csv",
        "table_speed": 1.25,
        "color": "#64748b",
        "style": "-"
    },
    "Radial dry run (75%)": {
        "file": "results/radial_motion_analysis.csv",
        "table_speed": 3.75,
        "color": "#2563eb",
        "style": "--"
    },
    "Integrated welding (75%)": {
        "file": "results/integrated_welding_analysis.csv",
        "table_speed": 3.75,
        "color": "#15803d",
        "style": "-."
    }
}

required = {
    "time_s",
    "tcp_x_m",
    "tcp_y_m",
    "tcp_z_m",
    "radius_m",
    "radial_error_mm",
    "height_error_mm",
    "tracking_error_mm",
    "relative_angle_deg",
    "phase_error_deg",
    "table_angle_deg",
    "table_error_deg"
}

for name, exp in experiments.items():

    data = np.genfromtxt(
        exp["file"],
        delimiter=",",
        names=True
    )

    assert required.issubset(data.dtype.names)
    assert len(data) == 361
    assert np.all(np.diff(data["time_s"]) > 0)

    assert np.isclose(data["time_s"][0], 0)
    assert np.isclose(data["time_s"][-1], 72)

    for column in required:
        assert np.all(np.isfinite(data[column]))

    exp["data"] = data

    print(f"Loaded {name}: {len(data)} samples")

plt.rcParams.update({
    "font.size": 11,
    "figure.figsize": (9, 5),
    "axes.grid": True,
    "grid.alpha": 0.22,
    "lines.linewidth": 1.5,
    "axes.spines.top": False,
    "axes.spines.right": False,
    "svg.fonttype": "none"
})

def save(name):
    plt.tight_layout()
    plt.savefig(
        folder / f"{name}.png",
        dpi=300,
        bbox_inches="tight"
    )
    plt.savefig(
        folder / f"{name}.svg",
        bbox_inches="tight"
    )
    plt.close()
    print("Saved:", name)


def rmse(values):
    return float(np.sqrt(np.mean(values**2)))


def plot_column(ax, column):

    for name, exp in experiments.items():

        d = exp["data"]

        ax.plot(
            d["time_s"],
            d[column],
            color=exp["color"],
            linestyle=exp["style"],
            label=name
        )


# FIGURE 1: Circular trajectories

alpha = np.linspace(0, 2*math.pi, 721)

fig, ax = plt.subplots(figsize=(7, 7))

ax.plot(
    240*np.cos(alpha),
    240*np.sin(alpha),
    color="black",
    linestyle=":",
    linewidth=2,
    label="Commanded circle"
)

for name, exp in experiments.items():

    d = exp["data"]

    ax.plot(
        d["tcp_x_m"]*1000,
        d["tcp_y_m"]*1000,
        color=exp["color"],
        linestyle=exp["style"],
        label=name
    )

    ax.scatter(
        d["tcp_x_m"][0]*1000,
        d["tcp_y_m"][0]*1000,
        color=exp["color"],
        s=30
    )

ax.set_xlabel("Relative TCP X [mm]")
ax.set_ylabel("Relative TCP Y [mm]")
ax.set_title("TCP trajectories in the rotating seam frame")
ax.set_aspect("equal", adjustable="box")
ax.legend(loc="upper right")

save("01_circular_trajectories")


# FIGURE 2: Geometric tracking errors

fig, axes = plt.subplots(
    2, 1, figsize=(9, 7), sharex=True
)

plot_column(axes[0], "radial_error_mm")
plot_column(axes[1], "height_error_mm")

axes[0].set_ylabel("Radial error [mm]")
axes[1].set_ylabel("Vertical error [mm]")
axes[1].set_xlabel("Simulation time [s]")

for ax in axes:
    ax.axhline(0, color="black", linewidth=0.8)

axes[0].legend()
fig.suptitle("Geometric TCP tracking errors")

save("02_geometric_tracking_errors")


# FIGURE 3: Cartesian tracking errors

fig, ax = plt.subplots()

plot_column(ax, "tracking_error_mm")

ax.set_xlabel("Simulation time [s]")
ax.set_ylabel("Cartesian tracking error [mm]")
ax.set_title("Time-referenced Cartesian tracking error")
ax.legend()

save("03_cartesian_tracking_error")


# FIGURE 4: Phase errors

fig, axes = plt.subplots(
    2, 1, figsize=(9, 7), sharex=True
)

plot_column(axes[0], "phase_error_deg")
plot_column(axes[1], "table_error_deg")

axes[0].set_ylabel("Relative TCP phase error [deg]")
axes[1].set_ylabel("Table angle error [deg]")
axes[1].set_xlabel("Simulation time [s]")

axes[0].legend()

fig.suptitle("Relative seam and rotary-table phase errors")

save("04_phase_errors")


# FIGURE 5: Equivalent timing offsets

fig, axes = plt.subplots(
    2, 1, figsize=(9, 7), sharex=True
)

for name, exp in experiments.items():

    d = exp["data"]

    tcp_delay = -d["phase_error_deg"]/5.0*1000

    table_delay = (
        d["table_error_deg"]
        / exp["table_speed"]
        * 1000
    )

    axes[0].plot(
        d["time_s"],
        tcp_delay,
        color=exp["color"],
        linestyle=exp["style"],
        label=name
    )

    axes[1].plot(
        d["time_s"],
        table_delay,
        color=exp["color"],
        linestyle=exp["style"],
        label=name
    )

for ax in axes:
    ax.axhline(
        200,
        color="black",
        linestyle=":",
        label="200 ms reference"
    )

axes[0].set_ylabel("TCP equivalent delay [ms]")
axes[1].set_ylabel("Table equivalent delay [ms]")
axes[1].set_xlabel("Simulation time [s]")

axes[0].legend()

fig.suptitle("Equivalent timing offsets")

save("05_equivalent_timing_offsets")


# FIGURE 6: Comparative RMSE

summary = []

for name, exp in experiments.items():

    d = exp["data"]

    radial = rmse(d["radial_error_mm"])
    vertical = rmse(d["height_error_mm"])
    cartesian = rmse(d["tracking_error_mm"])

    geometric = math.hypot(radial, vertical)

    interior = (
        (d["time_s"] >= 1.0) &
        (d["time_s"] <= 71.0)
    )

    tcp_delay = (
        -np.median(
            d["phase_error_deg"][interior]
        )/5.0*1000
    )

    table_delay = (
        np.median(
            d["table_error_deg"][interior]
        )/exp["table_speed"]*1000
    )

    summary.append({
        "experiment": name,
        "samples": len(d),
        "radial_rmse_mm": radial,
        "vertical_rmse_mm": vertical,
        "geometric_rmse_mm": geometric,
        "cartesian_rmse_mm": cartesian,
        "phase_rmse_deg": rmse(
            d["phase_error_deg"]
        ),
        "table_rmse_deg": rmse(
            d["table_error_deg"]
        ),
        "relative_coverage_deg":
            float(d["relative_angle_deg"][-1]),
        "tcp_equivalent_delay_ms":
            float(tcp_delay),
        "table_equivalent_delay_ms":
            float(table_delay)
    })

labels = ["Elevated", "Radial", "Integrated"]

x = np.arange(3)
width = 0.24

fig, axes = plt.subplots(
    1, 2, figsize=(11, 5)
)

for i, (key, label) in enumerate([
    ("radial_rmse_mm", "Radial"),
    ("vertical_rmse_mm", "Vertical"),
    ("geometric_rmse_mm", "Combined geometric")
]):

    bars = axes[0].bar(
        x+(i-1)*width,
        [s[key] for s in summary],
        width,
        label=label
    )

    axes[0].bar_label(
        bars, fmt="%.3f", fontsize=8,
        padding=3
    )

axes[0].set_xticks(x, labels)
axes[0].set_ylabel("RMSE [mm]")
axes[0].set_title("Geometric accuracy")
axes[0].set_ylim(
    0,
    1.25*max(
        s["geometric_rmse_mm"] for s in summary
    )
)
axes[0].legend(fontsize=9)

bars = axes[1].bar(
    x,
    [s["cartesian_rmse_mm"] for s in summary],
    color=[
        exp["color"]
        for exp in experiments.values()
    ]
)

axes[1].bar_label(
    bars, fmt="%.3f", padding=3
)

axes[1].set_xticks(x, labels)
axes[1].set_ylabel("RMSE [mm]")
axes[1].set_title("Time-referenced Cartesian accuracy")
axes[1].set_ylim(0, 5)

save("06_comparative_rmse")


# FIGURE 7: Integrated endpoint settling
# Values obtained from check_integrated_endpoint.py

settling_time = np.array([
    0, 0.2, 0.5, 1.0, 2.0, 3.0
])

robot_error = np.array([
    0.005268324,
    0.001838788,
    0.000378590,
    0.000027179,
    0.000000140,
    0.000000001
])

table_error = np.array([
    0.013089969,
    0.004576868,
    0.000942337,
    0.000067650,
    0.000000349,
    0.000000002
])

fig, ax = plt.subplots()

ax.semilogy(
    settling_time,
    robot_error,
    marker="o",
    label="Maximum robot joint error"
)

ax.semilogy(
    settling_time,
    table_error,
    marker="s",
    label="Rotary-table error"
)

ax.axhline(
    0.01,
    color="red",
    linestyle="--",
    label="Acceptance tolerance"
)

ax.set_xlabel("Time after nominal trajectory end [s]")
ax.set_ylabel("Absolute position error [rad]")
ax.set_title("Integrated experiment endpoint settling")
ax.legend()

save("07_integrated_endpoint_settling")


# FIGURE 8: Simulated welding timing
# Event times extracted from recorded /rosout logs

weld_on = 123.302
motion_start = 125.302
motion_end = 197.302
weld_off = 197.347

fig, ax = plt.subplots(figsize=(10, 4))

ax.barh(
    1,
    weld_off-weld_on,
    left=0,
    height=0.35,
    color="#b45309",
    label="Simulated welding ON"
)

ax.barh(
    0,
    motion_end-motion_start,
    left=motion_start-weld_on,
    height=0.35,
    color="#2563eb",
    label="Scheduled coordinated motion"
)

ax.text(
    (weld_off-weld_on)/2,
    1,
    "74.045 s",
    ha="center",
    va="center",
    color="white"
)

ax.text(
    motion_start-weld_on+36,
    0,
    "72.000 s",
    ha="center",
    va="center",
    color="white"
)

ax.axvline(
    motion_start-weld_on,
    color="black",
    linestyle=":"
)

ax.axvline(
    motion_end-weld_on,
    color="black",
    linestyle=":"
)

ax.set_yticks(
    [0, 1],
    ["Coordinated motion", "Welding state"]
)

ax.set_xlim(-1, 77)
ax.set_xlabel("Simulation time relative to welding ON [s]")
ax.set_title("Integrated simulated welding sequence")

save("08_welding_process_timing")


# Export comparative metrics

with open(
    folder / "experimental_summary.csv",
    "w",
    newline=""
) as f:

    writer = csv.DictWriter(
        f,
        fieldnames=list(summary[0].keys())
    )

    writer.writeheader()
    writer.writerows(summary)


# Preserve endpoint data used in Figure 7

with open(
    folder / "integrated_endpoint_samples.csv",
    "w",
    newline=""
) as f:

    writer = csv.writer(f)

    writer.writerow([
        "settling_time_s",
        "robot_error_rad",
        "table_error_rad"
    ])

    writer.writerows(zip(
        settling_time,
        robot_error,
        table_error
    ))


print("\n=== FINAL EXPERIMENTAL SUMMARY ===")

for row in summary:

    print("\n", row["experiment"])

    for key, value in row.items():

        if key == "experiment":
            continue

        print(f"{key}: {value}")


print("\nAll final figures generated.")
print("Output directory:", folder.resolve())
