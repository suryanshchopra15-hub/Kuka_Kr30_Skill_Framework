from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt

out = Path("results/v2_comparison")
out.mkdir(parents=True, exist_ok=True)

v1 = np.genfromtxt(
    "results/integrated_welding_analysis.csv",
    delimiter=",", names=True
)

v2 = np.genfromtxt(
    "results/v2_integrated_welding_analysis.csv",
    delimiter=",", names=True
)

ori1 = np.genfromtxt(
    out / "v1_orientation.csv",
    delimiter=",", names=True
)

for d in (v1, v2, ori1):
    assert len(d) == 361
    assert np.allclose(d["time_s"], np.linspace(0, 72, 361))
    assert all(np.isfinite(d[k]).all() for k in d.dtype.names)

def rmse(x):
    return np.sqrt(np.mean(x**2))

g1 = np.hypot(
    v1["radial_error_mm"], v1["height_error_mm"]
)

g2 = np.hypot(
    v2["radial_error_mm"], v2["height_error_mm"]
)

plots = [
    ("01_geometric_error",
     "Geometric tracking error", "Error (mm)",
     g1, g2),

    ("02_cartesian_error",
     "Time-referenced Cartesian tracking error", "Error (mm)",
     v1["tracking_error_mm"], v2["tracking_error_mm"]),

    ("03_orientation_error",
     "Torch orientation relative to surface normal", "Error (degrees)",
     ori1["orientation_error_deg"], v2["orientation_error_deg"]),

    ("04_phase_error",
     "Relative TCP phase error", "Phase error (degrees)",
     v1["phase_error_deg"], v2["phase_error_deg"]),

    ("05_equivalent_tracking_lag",
     "Equivalent TCP tracking lag", "Equivalent lag (ms)",
     -v1["phase_error_deg"] / 5 * 1000,
     -v2["phase_error_deg"] / 5 * 1000)
]

for name, title, ylabel, a, b in plots:
    fig, ax = plt.subplots(figsize=(11, 5))

    ax.plot(v1["time_s"], a, label="V1: Side-mounted")
    ax.plot(v2["time_s"], b, label="V2: Axial-mounted")

    ax.set_title(title)
    ax.set_xlabel("Trajectory time (s)")
    ax.set_ylabel(ylabel)
    ax.set_xlim(0, 72)
    ax.grid(alpha=0.3)
    ax.legend()

    fig.tight_layout()

    for ext in ("png", "svg"):
        fig.savefig(out / f"{name}.{ext}", dpi=300)

    plt.close(fig)

metrics = [
    ("Geometric RMSE (mm)", rmse(g1), rmse(g2)),
    ("Cartesian RMSE (mm)",
     rmse(v1["tracking_error_mm"]),
     rmse(v2["tracking_error_mm"])),
    ("Orientation RMSE (deg)",
     rmse(ori1["orientation_error_deg"]),
     rmse(v2["orientation_error_deg"]))
]

fig, axes = plt.subplots(1, 3, figsize=(12, 4.5))

for ax, (label, a, b) in zip(axes, metrics):
    bars = ax.bar(["V1", "V2"], [a, b])
    ax.set_title(label)
    ax.bar_label(bars, fmt="%.6f", padding=3)
    ax.set_ylim(0, max(a, b) * 1.25)
    ax.grid(axis="y", alpha=0.3)

fig.suptitle("V1 vs V2 Performance Comparison")
fig.tight_layout()

for ext in ("png", "svg"):
    fig.savefig(
        out / f"06_comparative_rmse.{ext}", dpi=300
    )

plt.close(fig)

with (out / "comparison_summary.csv").open("w") as f:
    f.write("metric,V1,V2\n")

    for label, a, b in metrics:
        f.write(f"{label},{a},{b}\n")
        print(f"{label}: V1={a:.6f}, V2={b:.6f}")

print("Comparison figures saved:", out)
