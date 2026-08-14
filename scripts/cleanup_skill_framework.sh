#!/bin/bash

echo ""
echo "========================================"
echo "Cleaning KUKA KR30 R2100 Skill Framework"
echo "========================================"
echo ""

echo "Stopping framework processes..."

# Gazebo / Gazebo Sim
pkill -TERM -f "ign gazebo" 2>/dev/null
pkill -TERM -f "gzserver" 2>/dev/null
pkill -TERM -f "gzclient" 2>/dev/null
pkill -TERM -f "ros_gz_sim" 2>/dev/null

# ROS 2 robot description
pkill -TERM -f "robot_state_publisher" 2>/dev/null

# MoveIt
pkill -TERM -f "move_group" 2>/dev/null

# RViz
pkill -TERM -f "rviz2" 2>/dev/null

# ros2_control
pkill -TERM -f "ros2_control_node" 2>/dev/null
pkill -TERM -f "controller_manager" 2>/dev/null
pkill -TERM -f "joint_state_broadcaster" 2>/dev/null
pkill -TERM -f "joint_trajectory_controller" 2>/dev/null

# Modular robotics framework
pkill -TERM -f "robot_skill_task_manager" 2>/dev/null
pkill -TERM -f "task_manager" 2>/dev/null

# Give processes time to shut down cleanly
sleep 3

echo ""
echo "Checking for remaining framework processes..."
echo ""

REMAINING=$(ps -eo pid=,cmd= | grep -E \
    "ign gazebo|gzserver|gzclient|ros_gz_sim|robot_state_publisher|move_group|rviz2|ros2_control_node|controller_manager|joint_state_broadcaster|joint_trajectory_controller|robot_skill_task_manager|task_manager" \
    | grep -v grep)

if [ -n "$REMAINING" ]; then
    echo "Some processes are still running:"
    echo "$REMAINING"
    echo ""
    echo "Forcing remaining processes to terminate..."

    pkill -KILL -f "ign gazebo" 2>/dev/null
    pkill -KILL -f "gzserver" 2>/dev/null
    pkill -KILL -f "gzclient" 2>/dev/null
    pkill -KILL -f "ros_gz_sim" 2>/dev/null
    pkill -KILL -f "robot_state_publisher" 2>/dev/null
    pkill -KILL -f "move_group" 2>/dev/null
    pkill -KILL -f "rviz2" 2>/dev/null
    pkill -KILL -f "ros2_control_node" 2>/dev/null
    pkill -KILL -f "controller_manager" 2>/dev/null
    pkill -KILL -f "joint_state_broadcaster" 2>/dev/null
    pkill -KILL -f "joint_trajectory_controller" 2>/dev/null
    pkill -KILL -f "robot_skill_task_manager" 2>/dev/null
    pkill -KILL -f "task_manager" 2>/dev/null

    sleep 2
fi

echo ""
echo "Remaining ROS 2 nodes:"
echo ""

ros2 node list 2>/dev/null || true

echo ""
echo "Cleanup complete."
echo ""