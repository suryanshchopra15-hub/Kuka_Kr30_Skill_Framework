# KUKA Robot Descriptions

This directory contains the KUKA ROS 2 support packages required by the
Modular Robotics Skill Framework for simulation of a KUKA KR30 R2100.

The packages included here provide the KR30 R2100 robot description, Gazebo
integration, MoveIt configuration, shared KUKA resources, and mock hardware
support.

## Included Packages

The following packages are retained for the KR30 R2100 simulation:

- `kuka_iontec_support` contains the URDF/Xacro, meshes and configuration
  for KUKA Iontec robots, including the KR30 R2100 model.

- `kuka_gazebo` provides Gazebo Sim integration and the Gazebo startup
  launch file.

- `kuka_kr_moveit_config` provides the MoveIt configuration used for
  KUKA KR robot planning.

- `kuka_resources` contains shared KUKA URDF, Xacro, configuration and
  launch resources.

- `kuka_mock_hardware_interface` provides the custom ROS 2 Control mock
  hardware interface used by the KUKA support packages.

## Structure of the Robot Support Packages

The robot support packages use directories for configuration, launch files,
meshes and robot descriptions where applicable.

For the KR30 R2100, the main robot model is located at:

`kuka_iontec_support/urdf/kr30_r2100.urdf.xacro`

### Xacro Files

Robot descriptions use Xacro files to define the robot structure and
ROS 2 Control integration.

The main robot model consists of a robot macro and an instantiating URDF
Xacro. Additional Xacro files provide ROS 2 Control and Gazebo integration.

The macro files contain the links and joints of the main serial chain,
including transformations, rotation axes, inertial properties, joint
position, velocity and effort limits, and mesh locations.

The macro follows ROS Industrial conventions:

- link names are `link_{i}`
- joint names are `joint_{i}`
- link and joint names support a `prefix` argument
- `base` represents the robot base frame
- `flange` provides the end effector attachment frame
- `tool0` represents the default tool frame

All macros also contain a fixed `world` frame. The transform from `world`
to `base_link` can be specified through the `origin` parameters.

## Xacro Naming

The KR30 R2100 model is named:

`kr30_r2100`

Its instantiated URDF Xacro is:

`kr30_r2100.urdf.xacro`

The MoveIt configuration provides the semantic information required for
planning, including planning groups, default states and collision checking
configuration.

The default planning group for the robot manipulator is:

`manipulator`

## Visualization

The KUKA support packages provide visualization launch files for inspecting
robot meshes and frames.

These launch files are intended for visualization only.

The Modular Robotics Skill Framework uses the integrated Gazebo and MoveIt
bringup described below for simulation and motion execution.

## Frame Conventions

The main robot chain follows the frame conventions used by the KUKA robot
description and ROS Industrial.

The main frames include:

- `world`
- `base`
- `base_link`
- `link_1` through `link_6`
- `flange`
- `tool0`

The current KR30 simulation also exposes the tool and TCP frames used by
the Modular Robotics Skill Framework.

## Collision Geometry

Simplified collision meshes are provided for collision checking and motion
planning.

## Joint Limits

The support package provides joint limits used by MoveIt for trajectory
planning and time parameterization, including velocity and acceleration
limits.

## Extending the Robot Model

Additional equipment such as end effectors, tooling or surrounding
equipment should be added through a dedicated robot description extension
rather than modifying the base robot model unnecessarily.

End effectors can be attached to the `flange` frame.

## KR30 R2100

The included KR30 R2100 model is:

`kuka_iontec_support/urdf/kr30_r2100.urdf.xacro`

The model provides:

- Link and joint transformations
- Joint position limits
- Joint velocity limits
- Joint effort limits
- Inertial properties
- Simplified collision geometry
- Gazebo support
- ROS 2 Control integration

This model is the robot description used by the Modular Robotics Skill
Framework's simulation environment.

## Supported KR30 Features

For the KR30 R2100 included in this project:

| Feature | Support |
|---|---|
| Gazebo simulation | Yes |
| ROS 2 Control | Yes |
| MoveIt planning | Yes |
| GPIO support | Yes |
| External axis support | Available in robot description |

## Custom Mock Hardware

The repository includes a custom ROS 2 Control mock hardware interface.

It is used by the KUKA support packages for mock or fake hardware
configurations.

The primary Modular Robotics Skill Framework demonstration uses Gazebo
with `gz_ros2_control` rather than the mock hardware interface.

## Modes

The KUKA robot descriptions support three configuration modes:

- `hardware` for real robot driver configurations
- `mock` for mock hardware testing
- `gazebo` for Gazebo simulation

The Modular Robotics Skill Framework currently uses `gazebo` mode for its
primary KR30 R2100 simulation.

No physical KUKA controller is used by this project.

## Gazebo and MoveIt

The KR30 R2100 simulation can be started with:

```bash
ros2 launch kuka_gazebo gazebo_startup.launch.py \
  robot_model:=kr30_r2100 \
  robot_family:=iontec
```

The MoveIt server can then be started with:

```bash
ros2 launch kuka_kr_moveit_config moveit_server.launch.py \
  robot_model:=kr30_r2100 \
  robot_family:=iontec \
  use_sim_time:=true
```

The Modular Robotics Skill Framework combines these components through its
integrated bringup launch:

```bash
ros2 launch robot_skill_bringup gazebo_skill_demo.launch.py \
  robot_model:=kr30_r2100 \
  robot_family:=iontec
```

Upstream and License

These KUKA support packages originate from the
KUKA Robot Descriptions
project.

The included packages retain their respective upstream license and
attribution information. See LICENSE for licensing details.
