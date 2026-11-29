# Modular Robotics Skill Framework

ROS 2 packages implementing reusable robotic skills for
the simulated KUKA KR30 R2100 welding cell.

## Packages

| Package | Responsibility |
|---|---|
| robot_skill_bringup | Integrated launch configuration |
| robot_skill_interfaces | ExecuteTask action interface |
| robot_skill_primitives | Motion and welding primitives |
| robot_skill_planner | Planning, IK, TF and execution |
| robot_skill_manager | Skills and validated radial execution |
| robot_skill_task_manager | Task action server |
| robot_skill_examples | Example task clients |
| robot_skill_welding_cell | Seam geometry, synchronization, process state and cell model |

## Architecture

```text
Task client
    |
Task Manager
    |
Skill Manager
    |
Reusable Skills
    |
Primitives and Planning
    |
MoveIt / Coordinated Trajectory Execution
    |
Robot Controller + Rotary Table Controller
    |
Gazebo Simulation
```

## Integrated welding execution

The validated execution path performs:

1. Initial configuration and planning scene verification.
2. Collision-aware approach execution.
3. Approach settling.
4. Simulated welding activation.
5. Synchronized robot and rotary-table motion.
6. Simulated welding deactivation.
7. Final endpoint verification.
8. Task result reporting.

## Documentation

See the [workspace README](../../README.md) for
installation, simulation commands, experimental
results, reproducibility and limitations.

See the [changelog](../../CHANGELOG.md) for
development history.
