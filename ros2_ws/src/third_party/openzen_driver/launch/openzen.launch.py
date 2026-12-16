from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = Path(get_package_share_directory("openzen_driver")) / "config" / "openzen.yaml"

    return LaunchDescription(
        [
            DeclareLaunchArgument("sensor_name", default_value="devicefile:/dev/snow_robot_imu"),
            DeclareLaunchArgument("sensor_interface", default_value="LinuxDevice"),
            DeclareLaunchArgument("baudrate", default_value="921600"),
            DeclareLaunchArgument("frame_id", default_value="imu_link"),
            Node(
                package="openzen_driver",
                executable="openzen_node",
                namespace="openzen",
                name="openzen_node",
                output="screen",
                parameters=[
                    str(config),
                    {
                        "sensor_name": LaunchConfiguration("sensor_name"),
                        "sensor_interface": LaunchConfiguration("sensor_interface"),
                        "baudrate": ParameterValue(
                            LaunchConfiguration("baudrate"), value_type=int
                        ),
                        "frame_id": LaunchConfiguration("frame_id"),
                    },
                ],
            ),
        ]
    )
