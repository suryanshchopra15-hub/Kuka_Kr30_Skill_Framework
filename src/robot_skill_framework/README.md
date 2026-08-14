# Modular Robotics Skill Framework

This directory contains the ROS 2 packages that implement the Modular
Robotics Skill Framework for the simulated KUKA KR30 R2100.

## Packages

- `robot_skill_bringup` 
  Launch files for the integrated simulation and framework startup.

- `robot_skill_interfaces` 
  ROS 2 action interfaces used to submit robot tasks.

- `robot_skill_primitives` 
  Reusable low level motion and utility primitives.

- `robot_skill_planner` 
  Motion planning, inverse kinematics, robot state handling and trajectory
  execution.

- `robot_skill_manager` 
  Reusable robot skills and skill composition.

- `robot_skill_task_manager` 
  Task level action server connecting external task requests to skills.

- `robot_skill_examples` 
  Example clients for interacting with the framework.

## Architecture

```text
Task
  ↓
Task Manager
  ↓
Skill Manager
  ↓
Skills
  ↓
Primitives
  ↓
Planner
  ↓
MoveIt / Pilz
  ↓
ros2_control
  ↓
KUKA KR30 R2100 Simulation
```
