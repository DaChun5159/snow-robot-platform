import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_share = get_package_share_directory("snow_robot_bringup")
    default_config = os.path.join(
        bringup_share, "config", "rslidar_rs16.yaml"
    )
    default_rviz_config = os.path.join(
        bringup_share, "rviz", "rslidar_rs16.rviz"
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config_file",
                default_value=default_config,
                description="RoboSense RS16 driver configuration file",
            ),
            DeclareLaunchArgument("start_rviz", default_value="false"),
            DeclareLaunchArgument(
                "rviz_config", default_value=default_rviz_config
            ),
            Node(
                package="rslidar_sdk",
                executable="rslidar_sdk_node",
                output="screen",
                parameters=[
                    {"config_path": LaunchConfiguration("config_file")}
                ],
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                name="rslidar_rviz",
                output="screen",
                condition=IfCondition(LaunchConfiguration("start_rviz")),
                arguments=["-d", LaunchConfiguration("rviz_config")],
            ),
        ]
    )
