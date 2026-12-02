## V2.0.0 - 2026-12-02

- Implemented axial welding torch mounting.
- Generalized the TCP transformation using TF.
- Passed all 65 existing regression tests.
- Validated 37 welding waypoints and 368 configurations.
- Completed integrated coordinated welding execution.
- Analysed 361 synchronized experimental samples.
- Added six V1 and V2 comparative figures.
- Preserved the original V1 baseline and results.

# Changelog

All notable changes to this project will be documented in this file.

The project follows Semantic Versioning.

## [1.1.0] - 2026-11-30

### Added

- Independently controlled rotary welding positioner.
- Circular seam representation and trajectory generation.
- Coordinated robot and rotary-table motion model.
- Synchronized trajectory representation and execution.
- Reusable circular welding and table rotation skills.
- Simulated welding process state machine.
- TCP transformations and sequential seeded IK.
- Radially inward torch orientation.
- MoveIt collision-scene configuration.
- OMPL collision-aware approach planning.
- Sampled trajectory validation.
- Reusable validated radial execution module.
- Automatic endpoint settling and timestamp verification.
- Rosbag recording and offline experimental analysis.
- Three evaluated coordinated motion experiments.
- Eight comparative experimental figures.

### Changed

- Corrected relative seam and rotary-table synchronization.
- Added a common scheduled controller trajectory start.
- Configured simulation time for coordinated execution.
- Updated torch visual and collision geometry.
- Removed obsolete welding rod visual while preserving its reference frame.
- Added the validated trajectory execution path to CircularWeldSkill.
- Updated primitive registry test expectations.
- Expanded framework documentation.

### Verified

- Four integration packages built successfully.
- 65 tests passed in the selected regression suites.
- 340 sampled configurations validated for the radial plan.
- Integrated simulated welding action completed successfully.
- Final endpoint tolerance independently verified from recorded data.
- Integrated geometric tracking RMSE of approximately 0.145 mm.

### Limitations

- Simulation-only process validation.
- Approximately 200 ms equivalent tracking lag.
- Limited experimental trials.
- Previously validated radial trajectory required.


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
