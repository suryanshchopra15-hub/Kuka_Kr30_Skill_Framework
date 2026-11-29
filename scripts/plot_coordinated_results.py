import csv
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")

import matplotlib.pyplot as plt
import numpy as np

with open("results/coordinated_motion_analysis.csv") as f:
    rows = [
        {k: float(v) for k, v in r.items()}
        for r in csv.DictReader(f)
    ]

def values(key):
    return np.array([r[key] for r in rows])

folder = Path("results/figures")
folder.mkdir(exist_ok=True)

plt.rcParams.update({
    "font.size": 11,
    "figure.figsize": (8, 5),
    "axes.grid": True,
    "grid.alpha": 0.25,
    "lines.linewidth": 1.5,
})

def save(name):
    plt.tight_layout()
    plt.savefig(folder / f"{name}.png", dpi=300)
    plt.savefig(folder / f"{name}.svg")
    plt.close()
    print("Saved:", name)

t = values("time_s")

# Figure 1: Circular trajectory

alpha = np.linspace(0, 2 * math.pi, 721)

plt.figure()

plt.plot(
    240*np.cos(alpha),
    240*np.sin(alpha),
    "--",
    label="Commanded trajectory"
)

plt.plot(
    values("tcp_x_m")*1000,
    values("tcp_y_m")*1000,
    label="Measured trajectory"
)

plt.xlabel("Relative TCP X [mm]")
plt.ylabel("Relative TCP Y [mm]")
plt.title("TCP trajectory in the rotating seam frame")
plt.axis("equal")
plt.legend()

save("01_circular_trajectory")

# Figure 2: Tracking errors

plt.figure()

plt.plot(
    t, values("radial_error_mm"),
    label="Radial error"
)

plt.plot(
    t, values("height_error_mm"),
    label="Vertical error"
)

plt.plot(
    t, values("tracking_error_mm"),
    label="Cartesian tracking error"
)

plt.xlabel("Simulation time [s]")
plt.ylabel("Error [mm]")
plt.title("TCP trajectory tracking errors")
plt.legend()

save("02_tracking_errors")

# Figure 3: Equivalent timing offsets

plt.figure()

plt.plot(
    t,
    -values("phase_error_deg")/5.0*1000,
    label="Relative TCP equivalent delay"
)

plt.plot(
    t,
    values("table_error_deg")/1.25*1000,
    label="Rotary table equivalent delay"
)

plt.axhline(
    200,
    linestyle="--",
    label="200 ms reference"
)

plt.xlabel("Simulation time [s]")
plt.ylabel("Equivalent timing offset [ms]")
plt.title("Robot and rotary table timing offsets")
plt.legend()

save("03_synchronization_delay")

# Figure 4: Endpoint settling

settling_time = [0, 0.2, 0.5, 1.0, 2.0]

closure_error = [
    4.14203,
    1.46254,
    0.33073,
    0.12898,
    0.12592,
]

plt.figure()

plt.plot(
    settling_time,
    closure_error,
    marker="o",
    label="Measured closure error"
)

plt.xlabel("Time after trajectory completion [s]")
plt.ylabel("Closure error [mm]")
plt.title("TCP endpoint convergence")
plt.legend()

save("04_endpoint_settling")

print("\nAll experimental figures generated.")
