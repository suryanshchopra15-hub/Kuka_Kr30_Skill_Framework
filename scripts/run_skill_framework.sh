#!/bin/bash

WORKSPACE="${HOME}/ros2_ws"
ROS_DISTRO="humble"

MODE="$1"
TASK_NAME="$2"
PARAMETERS="$3"

usage() {
  echo ""
  echo "KR30 Modular Robotics Skill Framework"
  echo ""
  echo "Usage:"
  echo "  bash run_skill_framework.sh gazebo"
  echo "  bash run_skill_framework.sh bringup"
  echo "  bash run_skill_framework.sh demo"
  echo "  bash run_skill_framework.sh action <task_name>"
  echo "  bash run_skill_framework.sh action <task_name> '<json_parameters>'"
  echo ""
  echo "Examples:"
  echo "  bash run_skill_framework.sh gazebo"
  echo "  bash run_skill_framework.sh action move_joint_ready"
  echo "  bash run_skill_framework.sh action move_joint '{\"preset\":\"ready\"}'"
  echo "  bash run_skill_framework.sh action move_linear '{\"x\":1.10,\"y\":0.0,\"z\":1.30,\"qx\":0.0,\"qy\":1.0,\"qz\":0.0,\"qw\":0.0}'"
  echo ""
  exit 1
}

if [ -z "$MODE" ]; then
  usage
fi

echo ""
echo "========================================"
echo "KUKA KR30 R2100 Skill Framework"
echo "Mode: $MODE"
if [ -n "$TASK_NAME" ]; then
  echo "Task: $TASK_NAME"
fi
echo "========================================"
echo ""

launch_terminal() {
  local title="$1"
  local cmd="$2"

  if command -v gnome-terminal >/dev/null 2>&1; then
    gnome-terminal \
      --title="$title" \
      -- bash -lc "
        source /opt/ros/$ROS_DISTRO/setup.bash
        source \"$WORKSPACE/install/setup.bash\"

        echo '=== $title ==='
        echo ''

        $cmd

        echo ''
        echo '=== Process finished ==='
        echo ''
        exec bash
      "
  else
    echo "ERROR: gnome-terminal is not installed."
    echo "Run the ROS 2 command directly instead."
    exit 1
  fi
}

case "$MODE" in

  gazebo)
    launch_terminal \
      "KR30 R2100 Simulation" \
      "ros2 launch robot_skill_bringup gazebo_skill_demo.launch.py \
        robot_model:=kr30_r2100 \
        robot_family:=iontec"
    ;;

  bringup)
    launch_terminal \
      "KR30 R2100 MoveIt Bringup" \
      "ros2 launch robot_skill_bringup skill_demo.launch.py \
        robot_model:=kr30_r2100 \
        robot_family:=iontec"
    ;;

  demo)
    launch_terminal \
      "Robot Skill Demo Client" \
      "ros2 run robot_skill_examples demo_client"
    ;;

  action)
    if [ -z "$TASK_NAME" ]; then
      echo "ERROR: Task name is required."
      usage
    fi

    if [ -z "$PARAMETERS" ]; then
      ACTION_GOAL="{task_name: '$TASK_NAME', parameters: ''}"
    else
      ACTION_GOAL="{task_name: '$TASK_NAME', parameters: '$PARAMETERS'}"
    fi

    launch_terminal \
      "Task: $TASK_NAME" \
      "ros2 action send_goal \
        /execute_task \
        robot_skill_interfaces/action/ExecuteTask \
        \"$ACTION_GOAL\""
    ;;

  *)
    echo "ERROR: Unknown mode '$MODE'."
    echo "Supported modes: gazebo, bringup, demo, action"
    exit 1
    ;;

esac

echo ""
echo "Launcher command issued."
echo ""
