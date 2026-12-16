from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("sensor_name", default_value="devicefile:/dev/snow_robot_imu"),
            DeclareLaunchArgument("sensor_interface", default_value="LinuxDevice"),
            DeclareLaunchArgument("baudrate", default_value="921600"),
            DeclareLaunchArgument("frame_id", default_value="imu_link"),
            DeclareLaunchArgument("openzen_verbose", default_value="false"),
            DeclareLaunchArgument("discovery_timeout_sec", default_value="10.0"),
            Node(
                package="openzen_driver",
                executable="openzen_node",
                namespace="openzen",
                name="openzen_node",
                output="screen",
                parameters=[
                    {
                        "sensor_name": LaunchConfiguration("sensor_name"),
                        "sensor_interface": LaunchConfiguration("sensor_interface"),
                        "baudrate": ParameterValue(
                            LaunchConfiguration("baudrate"), value_type=int
                        ),
                        "frame_id": LaunchConfiguration("frame_id"),
                        "openzen_verbose": ParameterValue(
                            LaunchConfiguration("openzen_verbose"), value_type=bool
                        ),
                        "discovery_timeout_sec": ParameterValue(
                            LaunchConfiguration("discovery_timeout_sec"), value_type=float
                        ),
                    }
                ],
                remappings=[("/openzen/data", "/imu/data")],
            ),
        ]
    )
