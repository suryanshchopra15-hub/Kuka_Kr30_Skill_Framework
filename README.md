# Modular Robotics Skill Framework

A modular ROS 2 robotics framework developed around a simulated KUKA KR30 R2100 industrial manipulator with a welding torch end effector.

The framework demonstrates reusable motion primitives, composable robot skills, motion planning, trajectory execution, and task level control.

The project is designed as a software focused robotics framework for learning, demonstrating, and extending modular robot capabilities. It uses a simulated robot only. No physical robot is required for the current project.

## Overview

The framework separates robot functionality into reusable layers:

```text
ROS 2 Action
    |
    v
Task Manager
    |
    v
Skill Manager
    |
    +--------------------+
    |                    |
    v                    v
Skills              Primitive Factory
    |                    |
    |                    +--> MoveJoint
    |                    +--> MovePose
    |                    +--> MoveLinear
    |                    +--> Wait
    |
    +--> MoveHome
    +--> MoveJoint
    +--> MovePose
    +--> MoveLinear
    +--> ApproachAndInspect
    |
    v
Planner
    |
    +--> IK Solver
    +--> Pilz LIN
    |
    v
Trajectory Executor
    |
    v
ros2_control
    |
    v
KUKA KR30 R2100 Simulation
    |
    +--> Gazebo
    +--> MoveIt
    +--> RViz

```

The architecture is intentionally modular so that higher level robot behavior can be composed from reusable skills and lower level primitives.

## Project Goals

The framework was developed to demonstrate:

ROS 2 package architecture
Modular robotics software design
Motion planning with MoveIt
Cartesian linear motion with Pilz Industrial Motion Planner
Joint trajectory execution through ros2_control
Reusable motion primitives
Composable robot skills
Task level ROS 2 actions
Simulation based robot development
Automated testing and code quality checks

## Robot

The framework is developed around:

Robot: KUKA KR30 R2100
Family: Iontec
Degrees of Freedom: 6
End effector: Welding torch
Environment: Simulation

## End Effector

The simulated KR30 R2100 is configured with a welding torch as its end effector.

The robot model exposes the following relevant tool frames:

flange
  |
  +--> tool0
  |
  +--> tcp
  |
  +--> welding_torch

  The robot description and KUKA support packages are provided under:

src/kuka_robot_descriptions/

The current project uses:

kuka_iontec_support
kuka_gazebo
kuka_kr_moveit_config
kuka_resources
kuka_mock_hardware_interface

The primary KR30 model is:

kuka_iontec_support/urdf/kr30_r2100.urdf.xacro

## Framework Packages

### `robot_skill_bringup`

Provides the launch files used to start the complete framework.

The main integrated launch file is:

`gazebo_skill_demo.launch.py`

It brings up the integrated simulation and execution stack:

- Gazebo
- KUKA KR30 R2100
- ros2_control
- MoveIt
- RViz
- Task Manager

### `robot_skill_interfaces`

Defines the ROS 2 action interfaces used to execute robot tasks.

Current action:

`ExecuteTask.action`

The goal contains:

```text
string task_name
string parameters
```

The result contains:

```text
bool success
string message
```

The feedback contains:

```text
string current_skill
```

### `robot_skill_primitives`

Contains reusable low level robot primitives.

Current primitives:

```text
MoveJoint
MovePose
MoveLinear
Wait
```

The primitives delegate robot motion requests to the planner rather than
directly coupling application logic to the robot controller.

### `robot_skill_planner`

Responsible for motion planning, robot state handling and trajectory
execution.

Main components:

```text
planner.py
ik_solver.py
robot_state.py
trajectory_executor.py
```

The planner provides:

```text
Joint motion
Pose motion
Linear Cartesian motion
Robot state access
```
Linear Cartesian motion uses:

Pilz Industrial Motion Planner

Trajectory execution uses:

FollowJointTrajectory

through:

joint_trajectory_controller

### `robot_skill_manager`

Manages reusable robot skills and skill composition.

Current skills:

MoveHomeSkill
MoveJointSkill
MovePoseSkill
MoveLinearSkill
ApproachAndInspectSkill

Skills combine primitives and planner functionality into higher level robot
behaviors.

ApproachAndInspectSkill is currently demonstrated as a composite skill:

MoveJoint
   ↓
MoveLinear
   ↓
Wait

### `robot_skill_task_manager`

Provides the task level ROS 2 action server.

The action is exposed as:

/execute_task

The Task Manager receives a task request and routes it through the
Skill Manager for execution.

### `robot_skill_examples`

Contains example clients for interacting with the framework.

## Main Execution Flow

A typical task follows this path:
```text
ROS 2 action client
        |
        v
/execute_task
        |
        v
TaskManager
        |
        v
SkillManager
        |
        v
Skill
        |
        v
Primitive
        |
        v
Planner
        |
        v
MoveIt / Pilz
        |
        v
JointTrajectory
        |
        v
ros2_control
        |
        v
KR30 R2100 simulation
```

This separation allows skills to be changed or extended without directly rewriting controller level logic.

## Requirements

The project was developed for:

Ubuntu Linux
ROS 2 Humble
Python 3
Gazebo Sim
MoveIt 2
ros2_control
Pilz Industrial Motion Planner
RViz

## Workspace Setup

Clone or place the project in a ROS 2 workspace:

mkdir -p ~/ros2_ws/src
cd ~/ros2_ws

Source ROS 2:

source /opt/ros/humble/setup.bash

Build the workspace:

colcon build --symlink-install

Source the workspace:

source install/setup.bash

## Start the Complete Simulation

The recommended integrated launch is:

ros2 launch robot_skill_bringup gazebo_skill_demo.launch.py \
  robot_model:=kr30_r2100 \
  robot_family:=iontec

This launches the KR30 R2100 simulation together with the MoveIt and task execution stack.

## Verify the Runtime

Check the MoveIt services:

ros2 service list | grep -E "compute_ik|plan_kinematic_path"

Expected:

/compute_ik
/plan_kinematic_path

Check the controllers:

ros2 control list_controllers

Expected active controllers include:

joint_state_broadcaster
joint_trajectory_controller

Check the task action:

ros2 action info /execute_task

Expected:

Action servers: 1
    /task_manager

## Execute a Task

Joint task
ros2 action send_goal \
  /execute_task \
  robot_skill_interfaces/action/ExecuteTask \
  "{task_name: 'move_joint', parameters: '{\"preset\":\"ready\"}'}"
Linear Cartesian motion

A known valid demonstration target is:

x  = 1.10
y  = 0.0
z  = 1.30
qx = 0.0
qy = 1.0
qz = 0.0
qw = 0.0

Run:

ros2 action send_goal \
  /execute_task \
  robot_skill_interfaces/action/ExecuteTask \
  "{task_name: 'move_linear', parameters: '{\"x\":1.10,\"y\":0.0,\"z\":1.30,\"qx\":0.0,\"qy\":1.0,\"qz\":0.0,\"qw\":0.0,\"velocity_scaling\":1.0,\"acceleration_scaling\":1.0}'}"
Composite skill
ros2 action send_goal \
  /execute_task \
  robot_skill_interfaces/action/ExecuteTask \
  "{task_name: 'approach_and_inspect', parameters: '{\"joint_preset\":\"ready\",\"x\":1.10,\"y\":0.0,\"z\":1.30,\"velocity_scaling\":0.5,\"acceleration_scaling\":0.5,\"dwell\":1.0}'}"

This quaternion represents the tool orientation used by the demonstrated target pose.

Successful execution returns:

success: true
message: Task completed
Goal finished with status: SUCCEEDED

## Convenience Scripts

The repository contains optional developer and demonstration utilities:

scripts/
├── run_skill_framework.sh
└── cleanup_skill_framework.sh

Start the full simulation:

./scripts/run_skill_framework.sh gazebo

Clean up running framework processes:

./scripts/cleanup_skill_framework.sh

These scripts are convenience tools only. The ROS 2 launch files and packages remain the actual framework implementation.

## Testing

The project includes package level tests and framework smoke tests.

Run the framework tests:

PYTHONNOUSERSITE=1 colcon test \
  --packages-select \
  robot_skill_primitives \
  robot_skill_manager \
  robot_skill_planner \
  robot_skill_task_manager \
  --event-handlers console_direct+

Inspect the test results:

PYTHONNOUSERSITE=1 colcon test-result --verbose

The framework has been validated through:

Primitive tests
Skill Manager tests
Planner tests
Task Manager tests
Code style checks
Documentation style checks
End to end ROS 2 action execution
KR30 R2100 simulation
Gazebo
MoveIt
RViz
ros2_control
Pilz LIN

## Example Composite Workflow

One of the current demonstration workflows is:

ApproachAndInspect
        |
        +--> MoveJoint
        |
        +--> MoveLinear
        |
        +--> Wait

This demonstrates how higher level behavior can be assembled from reusable building blocks.

## Design Principles

The framework follows several principles:

### Separation of concerns

Task management, skill management, planning, primitives, and trajectory execution are kept separate.

### Reusability

Motion primitives are designed to be used by multiple skills.

### Planner abstraction

Skills do not directly implement controller logic. Motion requests are delegated to the planner.

### Simulation first

The framework is designed to operate entirely in simulation so that development and demonstration do not depend on access to a physical robot.

### Extensibility

Additional skills and primitives can be added without restructuring the entire framework.

## Repository Structure

```text
ros2_ws/
├── README.md
├── .gitignore
├── scripts/
│   ├── run_skill_framework.sh
│   └── cleanup_skill_framework.sh
└── src/
    ├── robot_skill_framework/
    │   ├── robot_skill_bringup/
    │   ├── robot_skill_examples/
    │   ├── robot_skill_interfaces/
    │   ├── robot_skill_manager/
    │   ├── robot_skill_planner/
    │   ├── robot_skill_primitives/
    │   └── robot_skill_task_manager/
    └── kuka_robot_descriptions/
        ├── kuka_gazebo/
        ├── kuka_iontec_support/
        ├── kuka_kr_moveit_config/
        ├── kuka_mock_hardware_interface/
        └── kuka_resources/
```
Generated ROS 2 directories are not part of the source repository:

build/
install/
log/

## Project Scope

This repository represents a simulation based modular robotics framework.

It does not provide physical robot control.

The KUKA KR30 R2100 is used as the target robot model for development and simulation architecture. The framework is intentionally designed so that the high level software concepts are not tightly coupled to one specific physical robot controller.

## Future Extensions

Potential extensions include:

- Task cancellation and preemption
- Richer action feedback
- Planning scene management
- Collision object handling
- Additional motion primitives
- More complex skill sequences
- Perception driven tasks
- Welding process skills
- Tool and TCP configuration
- Sensor integration
- Task parameter schemas
- Execution monitoring and fault recovery
- Hardware interface integration

## License and Third Party Components

The modular robotics framework code is separate from the KUKA robot description packages used for simulation.

The KUKA description packages are third party software and retain their respective upstream licensing and attribution.

See the package licenses and `src/kuka_robot_descriptions/LICENSE` for the applicable licensing information.

## Author

Suryansh Chopra

Master's student in Intelligent Manufacturing
TU Clausthal
