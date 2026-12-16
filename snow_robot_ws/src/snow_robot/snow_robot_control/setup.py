from glob import glob

from setuptools import find_packages, setup

package_name = "snow_robot_control"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    tests_require=["pytest"],
    zip_safe=True,
    maintainer="snow_robot maintainers",
    maintainer_email="maintainer@example.com",
    description="IMU feedback motion control for the tracked snow robot.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "yaw_rate_controller_node = "
            "snow_robot_control.yaw_rate_controller_node:main",
            "turn_angle_controller_node = "
            "snow_robot_control.turn_angle_controller_node:main",
            "heading_hold_controller_node = "
            "snow_robot_control.heading_hold_controller_node:main",
        ],
    },
)
