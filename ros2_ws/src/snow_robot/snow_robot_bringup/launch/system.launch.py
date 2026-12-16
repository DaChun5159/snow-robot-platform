import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def include(package, filename, *, condition=None, arguments=None):
    share = get_package_share_directory(package)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(share, "launch", filename)
        ),
        condition=condition,
        launch_arguments=(arguments or {}).items(),
    )


def generate_launch_description():
    bringup_share = get_package_share_directory("snow_robot_bringup")
    default_lidar_config = os.path.join(
        bringup_share, "config", "rslidar_rs16.yaml"
    )

    start_base = LaunchConfiguration("start_base")
    start_imu = LaunchConfiguration("start_imu")
    start_lidar = LaunchConfiguration("start_lidar")
    start_gnss = LaunchConfiguration("start_gnss")
    start_control = LaunchConfiguration("start_control")

    return LaunchDescription(
        [
            DeclareLaunchArgument("start_base", default_value="true"),
            DeclareLaunchArgument("base_dry_run", default_value="false"),
            DeclareLaunchArgument(
                "base_enable_motion_commands", default_value="false"
            ),
            DeclareLaunchArgument("start_imu", default_value="true"),
            DeclareLaunchArgument(
                "imu_sensor_name",
                default_value="devicefile:/dev/snow_robot_imu",
            ),
            DeclareLaunchArgument(
                "imu_sensor_interface",
                default_value="LinuxDevice",
            ),
            DeclareLaunchArgument("imu_baudrate", default_value="921600"),
            DeclareLaunchArgument("start_gnss", default_value="false"),
            DeclareLaunchArgument(
                "gnss_serial_capture_directory", default_value=""
            ),
            DeclareLaunchArgument("start_lidar", default_value="false"),
            DeclareLaunchArgument("start_lidar_rviz", default_value="false"),
            DeclareLaunchArgument(
                "lidar_config", default_value=default_lidar_config
            ),
            DeclareLaunchArgument("start_control", default_value="false"),
            DeclareLaunchArgument(
                "start_angle_controller", default_value="false"
            ),
            DeclareLaunchArgument(
                "start_heading_hold_controller", default_value="false"
            ),
            include(
                "snow_robot_gnss",
                "gnss.launch.py",
                condition=IfCondition(start_gnss),
                arguments={
                    "serial_capture_directory": LaunchConfiguration(
                        "gnss_serial_capture_directory"
                    )
                },
            ),
            include(
                "snow_robot_bringup",
                "base.launch.py",
                condition=IfCondition(start_base),
                arguments={
                    "dry_run": LaunchConfiguration("base_dry_run"),
                    "enable_motion_commands": LaunchConfiguration(
                        "base_enable_motion_commands"
                    ),
                },
            ),
            include(
                "snow_robot_bringup",
                "imu.launch.py",
                condition=IfCondition(start_imu),
                arguments={
                    "sensor_name": LaunchConfiguration("imu_sensor_name"),
                    "sensor_interface": LaunchConfiguration(
                        "imu_sensor_interface"
                    ),
                    "baudrate": LaunchConfiguration("imu_baudrate"),
                },
            ),
            include(
                "snow_robot_bringup",
                "lidar.launch.py",
                condition=IfCondition(start_lidar),
                arguments={
                    "config_file": LaunchConfiguration("lidar_config"),
                    "start_rviz": LaunchConfiguration("start_lidar_rviz"),
                },
            ),
            include(
                "snow_robot_control",
                "control.launch.py",
                condition=IfCondition(start_control),
                arguments={
                    "start_angle_controller": LaunchConfiguration(
                        "start_angle_controller"
                    ),
                    "start_heading_hold_controller": LaunchConfiguration(
                        "start_heading_hold_controller"
                    ),
                },
            ),
        ]
    )
