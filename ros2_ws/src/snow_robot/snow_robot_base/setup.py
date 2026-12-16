from setuptools import find_packages, setup

package_name = "snow_robot_base"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", ["config/base.yaml"]),
    ],
    install_requires=["setuptools"],
    tests_require=["pytest"],
    zip_safe=True,
    maintainer="snow_robot maintainers",
    maintainer_email="maintainer@example.com",
    description="ROS 2 serial base driver for the tracked snow robot.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "base_driver_node = snow_robot_base.base_driver_node:main",
        ],
    },
)
