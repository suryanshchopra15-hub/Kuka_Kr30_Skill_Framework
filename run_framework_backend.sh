#!/bin/bash

###############################################################################
# Paths
###############################################################################

ROS_WS=~/ros2_ws
GENERATED_URDF="$ROS_WS/generated/kr30_r2100.urdf"
XACRO_FILE="$ROS_WS/src/kuka_robot_descriptions/kuka_iontec_support/urdf/kr30_r2100.urdf.xacro"

echo ""
echo "========================================"
echo "KR30 Framework Backend"
echo "========================================"
echo ""

###############################################################################
# Generate URDF
###############################################################################

source /opt/ros/humble/setup.bash
source "$ROS_WS/install/setup.bash"

echo "Generating URDF..."

ros2 run xacro xacro \
    "$XACRO_FILE" \
    mode:=gazebo \
    > "$GENERATED_URDF"

echo "URDF generated."

###############################################################################
# Gazebo
###############################################################################

gnome-terminal --title="Gazebo" -- bash -c '
source /opt/ros/humble/setup.bash

export QT_QPA_PLATFORM=xcb
export LIBGL_DRI3_DISABLE=1
export MESA_GL_VERSION_OVERRIDE=3.3
export GZ_SIM_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib

ign gazebo empty.sdf -r --render-engine ogre

exec bash
'

sleep 10

###############################################################################
# Robot State Publisher
###############################################################################

gnome-terminal --title="Robot State Publisher" -- bash -c "
source $ROS_WS/install/setup.bash

ros2 run robot_state_publisher robot_state_publisher \
    $GENERATED_URDF

exec bash
"

sleep 8

###############################################################################
# Spawn Robot
###############################################################################

gnome-terminal --title="Spawn Robot" -- bash -c "
source $ROS_WS/install/setup.bash

ros2 run ros_gz_sim create \
    -file $GENERATED_URDF \
    -name kr30

exec bash
"

sleep 10

###############################################################################
# Controllers
###############################################################################

gnome-terminal --title="Controllers" -- bash -c '
source ~/ros2_ws/install/setup.bash

ros2 control load_controller --set-state active joint_state_broadcaster

sleep 2

ros2 control load_controller --set-state active joint_trajectory_controller

sleep 2

ros2 control list_controllers

exec bash
'

sleep 10

###############################################################################
# MoveIt
###############################################################################

gnome-terminal --title="MoveIt" -- bash -c '
source ~/ros2_ws/install/setup.bash

ros2 launch kuka_kr_moveit_config moveit_server.launch.py \
    robot_model:=kr30_r2100 \
    robot_family:=iontec \
    use_sim_time:=true

exec bash
'

echo ""
echo "Backend is ready."
echo ""
echo "Run your framework test :"

