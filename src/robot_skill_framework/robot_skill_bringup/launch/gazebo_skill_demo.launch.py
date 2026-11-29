from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    TimerAction,
)
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def launch_setup(context, *args, **kwargs):

    robot_model = LaunchConfiguration("robot_model")
    robot_family = LaunchConfiguration("robot_family")

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                get_package_share_directory("kuka_gazebo"),
                "/launch/gazebo_startup.launch.py",
            ]
        ),
        launch_arguments={
            "robot_model": robot_model,
            "robot_family": robot_family,
            "use_gui": "true",
        }.items(),
    )

    moveit_server = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                get_package_share_directory("kuka_kr_moveit_config"),
                "/launch/moveit_server.launch.py",
            ]
        ),
        launch_arguments={
            "robot_model": robot_model,
            "robot_family": robot_family,
            "use_sim_time": "true",
        }.items(),
    )

    welding_cell = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                get_package_share_directory("robot_skill_welding_cell"),
                "/launch/welding_cell_spawn.launch.py",
            ]
        ),
    )

    task_manager = Node(
        package="robot_skill_task_manager",
        executable="task_manager",
        name="task_manager",
        output="screen",
        parameters=[{"use_sim_time": True}],
    )

    delayed_moveit = TimerAction(
        period=10.0,
        actions=[moveit_server],
    )

    delayed_task_manager = TimerAction(
        period=20.0,
        actions=[task_manager],
    )

    return [
        gazebo,
        welding_cell,
        delayed_moveit,
        delayed_task_manager,
    ]


def generate_launch_description():

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "robot_model",
                default_value="kr30_r2100",
            ),
            DeclareLaunchArgument(
                "robot_family",
                default_value="iontec",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
