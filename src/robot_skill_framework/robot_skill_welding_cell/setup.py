from setuptools import find_packages, setup


package_name = "robot_skill_welding_cell"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            [f"resource/{package_name}"],
        ),
        (
            f"share/{package_name}",
            ["package.xml"],
        ),
        (
            f"share/{package_name}/launch",
            [
                "launch/welding_cell_demo.launch.py",
                "launch/welding_cell_spawn.launch.py",
            ],
        ),
        (
            f"share/{package_name}/urdf",
            [
                "urdf/welding_cell.xacro",
                "urdf/welding_cell_ros2_control.xacro",
            ],
        ),
        (
            f"share/{package_name}/config",
            ["config/rotary_table_controllers.yaml"],
        ),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={},
)