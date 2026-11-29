import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node


def generate_launch_description():
    package_share = get_package_share_directory(
        "robot_skill_welding_cell"
    )

    xacro_file = os.path.join(
        package_share,
        "urdf",
        "welding_cell.xacro",
    )

    controller_config = os.path.join(
        package_share,
        "config",
        "rotary_table_controllers.yaml",
    )

    robot_description = xacro.process_file(xacro_file).toxml()

    gazebo = ExecuteProcess(
    cmd=[
        "ign",
        "gazebo",
        "empty.sdf",
        "-r",
        "-v1",
    ],
    additional_env={
        "GZ_SIM_SYSTEM_PLUGIN_PATH": "/opt/ros/humble/lib",
    },
    output="screen",
)

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="welding_cell_state_publisher",
        output="screen",
        parameters=[
            {
                "robot_description": robot_description,
                "use_sim_time": True,
            }
        ],
    )

    spawn_cell = TimerAction(
        period=3.0,
        actions=[
            Node(
                package="ros_gz_sim",
                executable="create",
                arguments=[
                    "-topic",
                    "robot_description",
                    "-name",
                    "welding_cell",
                ],
                output="screen",
            )
        ],
    )

    joint_state_broadcaster = TimerAction(
        period=6.0,
        actions=[
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=[
                    "joint_state_broadcaster",
                    "--controller-manager",
                    "/controller_manager",
                    "--param-file",
                    controller_config,
                ],
                output="screen",
            )
        ],
    )

    rotary_table_controller = TimerAction(
        period=8.0,
        actions=[
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=[
                    "rotary_table_controller",
                    "--controller-manager",
                    "/controller_manager",
                    "--param-file",
                    controller_config,
                ],
                output="screen",
            )
        ],
    )

    return LaunchDescription(
        [
            gazebo,
            robot_state_publisher,
            spawn_cell,
            joint_state_broadcaster,
            rotary_table_controller,
        ]
    )
