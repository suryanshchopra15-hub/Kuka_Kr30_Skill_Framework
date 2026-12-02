> **V2 axial torch configuration**
>
> See [V2 documentation](README_V2.md) for updated
> experimental results and trajectory information.
>
> The original documentation below describes V1.
> Do not execute V1 joint trajectories with V2 mounting.

# Modular Robotics Skill Framework

## Overview

A ROS 2 based modular robotics framework for coordinated
robotic welding in a simulated manufacturing cell.

The framework integrates a six-axis KUKA KR30 R2100
industrial robot with an independently controlled rotary
positioner, MoveIt 2, Gazebo and ros2_control.

The main objective is to develop reusable robotic skills
that combine motion planning, process control and
coordinated trajectory execution.

The demonstrated welding process is simulated software
process control. Physical welding, material deposition
and weld quality are outside the validated scope.

## Development status

As of November 29, 2026:

- Integrated robotic welding skill demonstrated.
- Collision-aware approach planning demonstrated.
- Coordinated robot and rotary-table motion demonstrated.
- Simulated welding activation and deactivation verified.
- Automatic endpoint settling implemented.
- Three simulation experiments quantitatively evaluated.
- 65 regression tests passed in the selected test suites.
- Eight final comparative figures generated.

## System configuration

| Component | Configuration |
|---|---|
| Operating system | Ubuntu 22.04 |
| ROS distribution | ROS 2 Humble |
| Simulator | Gazebo Fortress |
| Robot | KUKA KR30 R2100 iontec |
| Robot degrees of freedom | 6 |
| External positioner | 1 rotary axis |
| Motion planning | MoveIt 2 |
| Approach planner | OMPL RRTConnect |
| Cartesian motion planning | Pilz |
| Controller interface | FollowJointTrajectory |
| Welding process | Simulated state machine |

## Framework packages

| Package | Responsibility |
|---|---|
| robot_skill_bringup | Integrated simulation launch |
| robot_skill_interfaces | Task action interfaces |
| robot_skill_primitives | Reusable motion and process primitives |
| robot_skill_planner | IK, TF, motion planning and execution |
| robot_skill_manager | Reusable skills and skill composition |
| robot_skill_task_manager | Task-level ROS 2 action server |
| robot_skill_examples | Example task clients |
| robot_skill_welding_cell | Cell model, seam generation, synchronization and welding process |

The KUKA robot description and simulation packages
are located in `src/kuka_robot_descriptions`.

## Architecture

```text
External task client
        |
        v
Task Manager (/execute_task)
        |
        v
Skill Manager
        |
        v
CircularWeldSkill
        |
        v
Validated radial execution
        |
        +-- Initial configuration verification
        +-- Planning scene verification
        +-- Collision-aware approach execution
        +-- Approach settling
        +-- Simulated welding activation
        +-- Synchronized trajectory execution
        +-- Simulated welding deactivation
        +-- Final endpoint settling
        |
        v
Task result
```

The robot and rotary table use separate trajectory
controllers with a common scheduled trajectory start.

## Welding cell configuration

- Circular workpiece radius: 0.24 m.
- Seam centre in world coordinates: (1.60, 0.0, 0.92) m.
- Rotary-table axis: local Z.
- Nominal simulated torch stand-off: 20 mm.
- Torch orientation: radially inward for the final experiment.
- Tool collision geometry: two cylindrical components.

The intentional fixed mounting contact between
`link_6` and `welding_torch` is allowed in MoveIt.
Other collision-matrix entries are preserved.

## Coordinated motion model

The relative seam progression is defined by:

```text
omega = welding_speed / seam_radius

alpha(t) = alpha_start + omega * t

theta(t) = -k * omega * t

phi(t) = alpha(t) + theta(t)
```

Where:

- alpha is the material angle in the rotating seam frame.
- theta is the rotary-table angle.
- phi is the TCP angular position in the world frame.
- k is the table motion allocation, between 0 and 1.

For the final experiment:

| Parameter | Value |
|---|---:|
| Table allocation | 0.75 |
| Start angle | 135 degrees |
| Robot angular travel around workpiece | 90 degrees |
| Rotary-table rotation | -270 degrees |
| Commanded relative seam coverage | 360 degrees |
| Seam trajectory points | 37 |
| Nominal trajectory duration | 72 s |

The final radial trajectory is generated and validated
before execution using ROS 2 and MoveIt services, then
loaded by the integrated welding skill.

## Workspace build

The following commands assume the required ROS 2,
Gazebo, MoveIt and controller dependencies are installed.

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

## Start the simulation

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 launch robot_skill_bringup \
gazebo_skill_demo.launch.py \
robot_model:=kr30_r2100 \
robot_family:=iontec
```

Keep the launch terminal running.

## Configure the collision scene

In a separate terminal:

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

PYTHONNOUSERSITE=1 python3 scripts/setup_collision_scene.py
PYTHONNOUSERSITE=1 python3 scripts/setup_torch_mount.py
```

These scripts must be reapplied after a fresh simulation
startup because the planning scene modifications are
runtime configuration.

Confirm that the home configuration is valid.

## Runtime verification

```bash
ros2 control list_controllers

ros2 control list_controllers \
-c /welding_cell/controller_manager

ros2 action list

ros2 topic info /clock
```

Required trajectory actions:

```text
/joint_trajectory_controller/follow_joint_trajectory

/welding_cell/rotary_table_controller/follow_joint_trajectory
```

The Task Manager exposes:

```text
/execute_task
```

## Demonstrate the integrated welding skill

The validated trajectory used in the final experiment is:

```text
results/validated_radial_planned_20261128_172523.json
```

The robot must be at the validated initial configuration
and the rotary table must be at zero.

Do not execute the saved trajectory from an arbitrary
robot configuration.

These commands are intended only for the demonstrated
Gazebo simulation.

First define the absolute path and create the action goal:

```bash
cd ~/ros2_ws

export PLAN="$PWD/results/validated_radial_planned_20261128_172523.json"

make_goal() {
    python3 -c '
import json, os, sys
print(json.dumps({
    "task_name": "circular_weld",
    "parameters": json.dumps({
        "validated_plan_path": os.environ["PLAN"],
        "plan_only": sys.argv[1] == "true",
        "welding_enabled": sys.argv[2] == "true"
    })
}))
' "$1" "$2"
}
```

### Validation-only execution

```bash
ros2 action send_goal \
/execute_task \
robot_skill_interfaces/action/ExecuteTask \
"$(make_goal true false)"
```

This does not command robot movement or activate welding.

### Complete integrated demonstration

After successful validation, confirm that no other
motion goals are active.

```bash
ros2 action send_goal \
/execute_task \
robot_skill_interfaces/action/ExecuteTask \
"$(make_goal false true)"
```

Expected task result:

```text
success: true
message: Task completed
Goal finished with status: SUCCEEDED
```

The simulated welding process is activated before
the scheduled synchronized motion and deactivated
after the trajectory actions complete.

## Validation methodology

The final radial seam plan includes:

- 37 sequential inverse kinematics solutions.
- Joint position and segment-average velocity checks.
- OMPL collision-aware approach planning.
- 42 approach waypoints.
- 340 sampled robot configuration checks.
- Conservative minimum sampled radial torch
  clearance of 9.804 mm.
- Approach joint tolerance of 0.003 rad.
- Final position tolerance of 0.01 rad.
- Endpoint settling verification.

Sampled collision validation is not a continuous
collision-free motion guarantee.

## Experimental evaluation

Three experiments were performed using the simulated cell.

| Metric | Elevated 25% | Radial 75% | Integrated 75% |
|---|---:|---:|---:|
| Valid samples | 361 | 361 | 361 |
| Radial RMSE [mm] | 0.500154 | 0.143045 | 0.143033 |
| Vertical RMSE [mm] | 0.175087 | 0.025444 | 0.023536 |
| Geometric RMSE [mm] | 0.529915 | 0.145290 | 0.144956 |
| Cartesian RMSE [mm] | 4.154320 | 4.178786 | 4.178818 |
| Relative coverage at 72 s [deg] | 359.011 | 358.994 | 358.993 |
| TCP equivalent delay [ms] | 199.224 | 199.987 | 199.987 |
| Table equivalent delay [ms] | 200.000 | 200.000 | 200.000 |

The integrated experiment achieved approximately
72.6% lower geometric RMSE than the elevated experiment.

Different orientations, heights and motion allocations
were used, so this comparison does not isolate the effect
of any individual design parameter.

Geometric RMSE describes radial and vertical deviation.
Time-referenced Cartesian RMSE also includes the
position error associated with temporal tracking lag.

## Integrated welding process verification

Recorded simulation events:

| Event | Simulation time [s] |
|---|---:|
| Simulated welding ON | 123.302 |
| Common scheduled trajectory start | 125.302 |
| Nominal trajectory end | 197.302 |
| Simulated welding OFF | 197.347 |

Both trajectory controllers reported successful execution.

The final position tolerance was satisfied by the
0.2-second post-trajectory sample.

The integrated rosbag contains 275900 messages,
including TF, joint states, controller feedback,
simulation clock and ROS logs.

## Reproduce the experimental analysis

Run from the workspace root with ROS 2 sourced.

```bash
PYTHONNOUSERSITE=1 python3 \
scripts/analyze_coordinated_motion.py \
bags/coordinated_final_20261128_152429

PYTHONNOUSERSITE=1 python3 \
scripts/analyze_radial_motion.py \
bags/radial_seam_dry_run_20261128_172643

PYTHONNOUSERSITE=1 python3 \
scripts/analyze_integrated_welding.py \
bags/integrated_welding_20261128_180038

PYTHONNOUSERSITE=1 python3 \
scripts/check_integrated_endpoint.py

PYTHONNOUSERSITE=1 python3 \
scripts/plot_final_comparison.py
```

These analysis scripts are configured for the recorded
experimental trajectories and their timestamps.

They are offline operations and do not command motion.

## Experimental figures

Generated PNG and SVG figures are stored in:

```text
results/final_figures/
```

The directory contains:

1. Circular TCP trajectories.
2. Geometric tracking errors.
3. Cartesian tracking errors.
4. Phase errors.
5. Equivalent timing offsets.
6. Comparative RMSE.
7. Integrated endpoint settling.
8. Simulated welding process timing.

Comparative numerical results are stored in
`results/final_figures/experimental_summary.csv`.

![Comparative experimental RMSE](results/final_figures/06_comparative_rmse.png)

## Regression testing

```bash
cd ~/ros2_ws

PYTHONNOUSERSITE=1 python3 -m pytest -q \
src/robot_skill_framework/robot_skill_welding_cell/test \
src/robot_skill_framework/robot_skill_manager/tests
```

Latest recorded result:

```text
65 passed
```

This result applies to the selected test suites,
not necessarily every test in the workspace.

## Repository structure

```text
ros2_ws/
|-- src/
|   |-- kuka_robot_descriptions/
|   `-- robot_skill_framework/
|-- scripts/
|-- results/
|   `-- final_figures/
|-- bags/
|-- docs/
|-- README.md
`-- CHANGELOG.md
```

## Limitations

- Simulation-only validation.
- No physical welding or material deposition.
- No physical robot accuracy or weld quality assessment.
- Single rotary-axis positioner.
- Circular seam geometry in the demonstrated scenario.
- Integrated radial execution uses a previously
  validated trajectory.
- Approximately 200 ms equivalent tracking lag.
- Limited experimental trials; no statistical
  repeatability study.
- Sampled rather than continuous collision validation.
- Incomplete industrial fault handling and safety validation.
- Welding activation is not precisely synchronized
  with physical arc initiation or termination.

Equivalent delay differences must not be interpreted
as directly measured controller synchronization precision.

## Future work

- Online coordinated Cartesian trajectory generation.
- Additional seam geometries and external axes.
- Improved trajectory tracking and latency compensation.
- Extended controller timeout and cancellation handling.
- Physical welding process integration.
- Hardware validation and repeatability experiments.

## Historical documentation

The original framework README is preserved in
[docs/README_baseline.md](docs/README_baseline.md)
as a historical reference.

The current README takes precedence for the
coordinated welding demonstration.

## License and Third Party Components

The modular robotics framework code is separate from the KUKA robot description packages used for simulation.

The KUKA description packages are third party software and retain their respective upstream licensing and attribution.

See the package licenses and `src/kuka_robot_descriptions/LICENSE` for the applicable licensing information.

## Author

Suryansh Chopra

Master's student in Intelligent Manufacturing
TU Clausthal
