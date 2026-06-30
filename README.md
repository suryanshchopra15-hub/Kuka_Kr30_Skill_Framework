# KUKA KR30 Welding Robot Simulation

## Overview

This repository contains the implementation developed as part of my Master's thesis on the visualization and simulation of a KUKA KR30 industrial robot for welding operations.

The project is developed using ROS 2 Humble, Gazebo Fortress, MoveIt 2, ros2_control, Xacro, and Python.

## Features

- KUKA KR30 robot model
- Xacro based robot description
- Automatic URDF generation
- Gazebo Fortress simulation
- ros2_control integration
- MoveIt 2 integration
- Welding torch end effector
- Tool Center Point (TCP)

## Software Stack

- Ubuntu 22.04
- ROS 2 Humble
- Gazebo Fortress
- MoveIt 2
- ros2_control
- Python

## Repository Structure

```
src/
generated/
README.md
LICENSE
CHANGELOG.md
```

## Build

```bash
cd ~/ros2_ws && \
source /opt/ros/humble/setup.bash && \
colcon build --symlink-install && \
source install/setup.bash
```

## Run

```bash
./run_stack.sh
```

## Versioning

This project follows Semantic Versioning.

## License

See the LICENSE file.

