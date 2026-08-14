from setuptools import find_packages
from setuptools import setup


package_name = "robot_skill_primitives"

setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            ["resource/" + package_name],
        ),
        (
            "share/" + package_name,
            ["package.xml"],
        ),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="suryansh",
    maintainer_email="suryansh@example.com",
    description="Parameterized robotics motion primitives.",
    license="Apache License 2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "test_move_pose = robot_skill_primitives.test_move_pose:main",
        ],
    },
)
