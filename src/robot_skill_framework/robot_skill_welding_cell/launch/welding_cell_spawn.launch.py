import os
import tempfile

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

    robot_description = xacro.process_file(
        xacro_file
    ).toxml()

    urdf_path = os.path.join(
        tempfile.gettempdir(),
        "robot_skill_welding_cell.urdf",
    )

    with open(urdf_path, "w", encoding="utf-8") as urdf_file:
        urdf_file.write(robot_description)

    welding_cell_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="welding_cell_state_publisher",
        namespace="welding_cell",
        output="screen",
        parameters=[
            {
                "robot_description": robot_description,
                "use_sim_time": True,
            }
        ],
        remappings=[
            ("tf", "/tf"),
            ("tf_static", "/tf_static"),
        ],
    )

    cell_static_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        arguments=[
            "--frame-id", "world",
            "--child-frame-id", "cell_base",
            "--x", "1.6",
            "--y", "0.0",
            "--z", "0.0",
            "--roll", "0.0",
            "--pitch", "0.0",
            "--yaw", "0.0",
        ],
        output="screen",
    )

    spawn_cell = TimerAction(
        period=5.0,
        actions=[
            Node(
                package="ros_gz_sim",
                executable="create",
                arguments=[
                    "-file",
                    urdf_path,
                    "-name",
                    "welding_cell",
                    "-allow_renaming",
                    "-x",
                    "1.6",
                    "-y",
                    "0.0",
                    "-z",
                    "0.0",
                    "-R",
                    "0.0",
                    "-P",
                    "0.0",
                    "-Y",
                    "0.0",
                ],
                output="screen",
            )
        ],
    )

    joint_state_broadcaster = TimerAction(
        period=8.0,
        actions=[
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=[
                    "joint_state_broadcaster",
                    "--controller-manager",
                    "/welding_cell/controller_manager",
                ],
                output="screen",
            )
        ],
    )

    rotary_table_controller = TimerAction(
        period=10.0,
        actions=[
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=[
                    "rotary_table_controller",
                    "--controller-manager",
                    "/welding_cell/controller_manager",
                    "--param-file",
                    controller_config,
                ],
                output="screen",
            )
        ],
    )

    return LaunchDescription(
        [
            welding_cell_state_publisher,
            cell_static_tf,
            spawn_cell,
            joint_state_broadcaster,
            rotary_table_controller,
        ]
    )
