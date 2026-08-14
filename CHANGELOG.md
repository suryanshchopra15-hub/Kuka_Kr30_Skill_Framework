# Changelog

All notable changes to this project will be documented in this file.

The project follows Semantic Versioning.

## [Unreleased]

### Added

- Placeholder for upcoming changes.

## [1.0.0] - 2026-08-14

### Added

- Modular Robotics Skill Framework.
- Framework package structure for bringup, interfaces, primitives, planning,
  skills, task management, and examples.
- Integrated Gazebo and MoveIt simulation bringup for the KUKA KR30 R2100.
- ROS 2 `ExecuteTask` action interface.
- Reusable robot motion primitives.
- Reusable robot skills and composite skill execution.
- Motion planning and robot state handling.
- Pilz based linear Cartesian motion planning.
- FollowJointTrajectory based trajectory execution through ros2_control.
- Task level ROS 2 action server.
- Example task client.
- Framework startup and cleanup convenience scripts.
- Package tests, smoke tests, and code quality checks.
- KUKA KR30 R2100 simulation with welding torch end effector and TCP frames.

### Changed

- Reorganized the project from the previous KR30 thesis project structure
  into the Modular Robotics Skill Framework.
- Reworked robot motion execution around planner, primitive, skill, and
  task manager layers.
- Reduced the included KUKA robot description packages to the components
  required for the KR30 R2100 simulation.
- Updated project documentation and simulation bringup.

### Removed

- Previous `kr30_thesis` project structure.
- Legacy `kr30_control` package.
- Unused KUKA robot family support packages.
- Legacy manual stack startup workflow.

## [0.1.1] - 2026-07-05

### Added

- Early modular robotics framework package structure.

## [0.1.0] - 2026-06-30

### Added

- Initial ROS 2 workspace.
- Initial KUKA KR30 R2100 robot description integration.
- Initial Gazebo simulation.
- Initial ros2_control integration.
- Initial MoveIt integration.
- Welding torch end effector.
- Tool Center Point (TCP).
- Initial project documentation.
