# V3: Reusable Additive Manufacturing Skill

## Overview

V3 extends the modular ROS 2 robotic welding skill
framework to coordinated multilayer additive manufacturing
using a KUKA KR30 R2100 and a rotary positioner.

The implementation demonstrates a reusable additive
manufacturing skill for cylindrical WAAM toolpaths in
a Gazebo simulation environment.

## Software Environment

- Ubuntu 22.04
- ROS 2 Humble
- Gazebo Fortress
- MoveIt 2
- ros2_control
- RViz2
- Python and NumPy

## Main Contributions

- Parametric cylindrical shell path generation.
- Coordinated robot and rotary table motion.
- Continuous multilayer inverse kinematics.
- Alternating circular deposition directions.
- OMPL approach planning.
- Accumulated material collision envelope validation.
- Synchronized trajectory execution.
- Reusable additive manufacturing skill integration.
- Simulated welding process control.
- Endpoint settling verification.
- Collision-validated final retract.
- Offline experimental performance evaluation.

## Manufacturing Parameters

| Parameter | Value |
|---|---:|
| Robot | KUKA KR30 R2100 |
| Robot axes | 6 |
| Coordinated external axes | 1 |
| Shell diameter | 400 mm |
| Number of layers | 10 |
| Nominal layer height | 3 mm |
| Nominal build height | 30 mm |
| First-to-last toolpath elevation | 27 mm |
| Deposition speed | 20 mm/s |
| Total deposition path length | 12.566 m |
| Waypoints per layer | 37 |
| Total deposition waypoints | 370 |
| Final retract distance | 50 mm |

## Execution Sequence

1. Runtime trajectory and collision validation.
2. Approach to the initial deposition position.
3. Simulated welding activation.
4. Synchronized circular deposition.
5. Simulated welding deactivation.
6. Endpoint settling verification.
7. Vertical transition to the next layer.
8. Reverse deposition direction.
9. Repeat until all ten layers are complete.
10. Execute the validated final retract.

The full experiment contains 21 motion phases.

## Experimental Results

The complete ten-layer experiment was conducted on
4 December 2026.

| Metric | Result |
|---|---:|
| Automated regression tests | 81 passed |
| Runtime configuration checks | 2175 |
| Successful motion phases | 21/21 |
| Simulated welding cycles | 10/10 |
| Analysis samples | 3160 |
| Radial RMSE | 0.038239 mm |
| Vertical RMSE | 0.002303 mm |
| Geometric RMSE | 0.038309 mm |
| Maximum geometric error | 0.056531 mm |
| Cartesian RMSE | 3.987486 mm |
| Maximum Cartesian error | 4.017878 mm |
| Phase RMSE | 1.142399 deg |
| Rotary table RMSE | 0.856803 deg |
| Maximum torch axis error | 0.000889 deg |
| Planned motion duration | 671.87 s |
| Executed simulation duration | 726.50 s |
| Final retract | Successful |

Geometric tracking error combines radial and vertical
deviations from the nominal cylindrical path.

Cartesian tracking error additionally includes
time-dependent angular position deviations.

## Experimental Figures

![Measured toolpath](results/v3/final_figures/01_measured_3d_toolpath.png)

![Geometric tracking](results/v3/final_figures/02_geometric_tracking_rmse.png)

![Cartesian tracking](results/v3/final_figures/03_cartesian_tracking_error.png)

Additional figures and numerical results are available in:

results/v3/final_figures/

## Experimental Evidence

- complete_am_tracking.csv
- complete_am_execution_log.txt
- am_coverage_verification.csv
- two_layer_dry_run_tracking.csv
- final_figures/layer_summary.csv

The raw experiment recording is stored locally in:

bags/v3_complete_am_20261204_202128/

The recording contains 1,493,532 ROS messages across
eight topics and occupies approximately 185.9 MiB.

Raw rosbag files are not included in the Git repository.

## Reproduction

Use an isolated ROS 2 Humble environment with the V3
workspace sourced and ROS_DOMAIN_ID set to 33.

Launch the simulation:

```bash
ros2 launch robot_skill_bringup gazebo_skill_demo.launch.py \
robot_model:=kr30_r2100 robot_family:=iontec
```

Prepare the collision scene:

```bash
PYTHONNOUSERSITE=1 python3 scripts/setup_collision_scene.py
PYTHONNOUSERSITE=1 python3 scripts/setup_torch_mount.py
```

Verify both trajectory controllers are active and the
home configuration passes validation.

Start rosbag recording before execution and confirm
all eight required topic subscriptions.

Execute the additive manufacturing task through the
/execute_task action using the validated V3 plan:

results/v3/validated_am_complete_continuous_20261204_000924.json

Task parameters:

- validated_plan_path: absolute path to the saved plan
- plan_only: false
- welding_enabled: true
- layers: 10

For a planning-only validation, set plan_only to true
and welding_enabled to false.

## Limitations

This implementation demonstrates simulation-based
coordinated motion and simulated welding activation.

It does not model physical material deposition,
thermal behavior, melt pool dynamics or weld quality.

A common tracking lag of approximately 200 ms is
suggested by the experimental data. Its precise
underlying cause has not been established.

Angular coverage while simulated welding is active
is approximately 358.95 to 359.12 degrees per layer.

This corresponds to an equivalent geometric arc gap
of approximately 3.08 to 3.68 mm. It is not a measured
physical weld defect.

The simulated process is activated approximately
2 seconds before scheduled trajectory motion.

Future work should synchronize process activation
and deactivation with measured TCP motion and
validated manufacturing process requirements.

The accumulated material is represented by a
conservative geometric collision envelope rather
than physical deposition simulation.

Comparisons with V1 and V2 are descriptive because
the experiments use different geometries and torch
orientations.

## Conclusion

V3 demonstrates the successful extension of a modular
robotic welding skill framework to reusable,
coordinated multilayer additive manufacturing.

All 21 motion phases were successfully executed,
including ten circular layers, nine vertical
transitions, an initial approach and a final retract.
