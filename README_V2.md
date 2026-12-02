# V2: Axial Torch Reusable Welding Framework

## Objective

Demonstrate the adaptability of the ROS 2 based reusable
robotic welding framework to a modified welding torch mounting.

## System

- KUKA KR30 R2100
- ROS 2 Humble
- Gazebo Fortress
- MoveIt 2
- Single-axis rotary positioner
- Reusable circular welding skill

## Modifications

1. Changed the torch mounting from lateral to axial.
2. Removed the hardcoded tool transformation from the IK solver.
3. Introduced model-derived TCP transformation through TF.
4. Regenerated the robot joint trajectory.
5. Validated the circular trajectory and collision-aware approach.

## Reused Components

- Circular seam generation
- Welding skill architecture
- Task and skill managers
- Robot and table synchronization
- Trajectory execution
- Simulated welding process state machine
- Endpoint settling verification

## Experimental Configuration

- Seam radius: 240 mm
- Welding height: 920 mm
- Torch orientation: radial inward
- Circular waypoints: 37
- Table contribution: 75%
- Table rotation: -270 degrees
- Nominal trajectory duration: 72 seconds
- Analysis interval: 0.2 seconds
- Analysis samples: 361

## Experimental Results

| Metric | V1 | V2 |
|---|---:|---:|
| IK solutions | 37/37 | 37/37 |
| Regression tests | 65/65 | 65/65 |
| Checked configurations | 340 | 368 |
| Approach waypoints | 42 | 46 |
| Approach duration (s) | 14.011 | 14.818 |
| Estimated torch clearance (mm) | 9.804 | 9.685 |
| Radial RMSE (mm) | 0.143033 | 0.222009 |
| Height RMSE (mm) | 0.023536 | 0.281655 |
| Geometric RMSE (mm) | 0.144956 | 0.358633 |
| Cartesian RMSE (mm) | 4.178818 | 4.191471 |
| Orientation RMSE (deg) | 0.003145 | 0.037833 |
| Equivalent TCP lag (ms) | 199.987 | 200.048 |
| Execution | Success | Success |

Both configurations achieved successful integrated execution.

The V2 configuration demonstrated framework adaptability,
although geometric and orientation errors increased relative
to the recorded V1 experiment.

## Experimental Evidence

Validated trajectory:
results/validated_radial_planned_20261202_193518.json

Processed experimental data:
results/v2_integrated_welding_analysis.csv

Comparative figures:
results/v2_comparison/

Original ROS bag:
bags/v2_integrated_welding_20261202_193753

Recorded timing:
- Welding ON: 156.902 s
- Common trajectory start: 158.902 s
- Nominal trajectory end: 230.902 s
- Welding OFF: 230.927 s

All 361 analysis samples were available.

Both robot and table errors were within the 0.01 rad
endpoint tolerance at the sample taken 0.2 seconds
after the nominal trajectory end.

## Reproduce Offline Analysis

From the sourced ROS 2 workspace:

    python3 scripts/analyze_v2_integrated_welding.py bags/v2_integrated_welding_20261202_193753
    python3 scripts/check_v2_integrated_endpoint.py
    python3 scripts/plot_v2_comparison.py

Raw ROS bags are preserved separately and are not
included in the Git repository.

## Limitations

- Simulation-based validation only.
- No physical welding or weld quality assessment.
- Collision validation is based on sampled configurations.
- Orientation error measures torch-axis alignment,
  not complete rotational pose accuracy.
- Equivalent tracking lag is inferred from phase error.
- No statistical repeatability study.
- No predefined geometric accuracy acceptance threshold.
- V1 joint trajectories must not be executed with V2 mounting.

## Conclusion

The reusable circular welding skill was successfully
executed after modifying the tool mounting and
regenerating the associated joint trajectory.

The experiment demonstrates adaptability and reuse
of the existing robotic welding architecture.
