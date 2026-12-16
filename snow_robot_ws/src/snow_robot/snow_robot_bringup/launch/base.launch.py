import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    base_share = get_package_share_directory("snow_robot_base")
    description_share = get_package_share_directory("snow_robot_description")
    default_config = os.path.join(base_share, "config", "base.yaml")
    urdf_path = os.path.join(description_share, "urdf", "snow_robot.urdf")
    with open(urdf_path, "r", encoding="utf-8") as urdf_file:
        robot_description = urdf_file.read()

    return LaunchDescription(
        [
            DeclareLaunchArgument("base_config", default_value=default_config),
            DeclareLaunchArgument("dry_run", default_value="false"),
            DeclareLaunchArgument(
                "enable_motion_commands", default_value="false"
            ),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                name="robot_state_publisher",
                output="screen",
                parameters=[{"robot_description": robot_description}],
            ),
            Node(
                package="snow_robot_base",
                executable="base_driver_node",
                name="snow_robot_base_node",
                output="screen",
                parameters=[
                    LaunchConfiguration("base_config"),
                    {
                        "dry_run": ParameterValue(
                            LaunchConfiguration("dry_run"), value_type=bool
                        ),
                        "enable_motion_commands": ParameterValue(
                            LaunchConfiguration("enable_motion_commands"),
                            value_type=bool,
                        ),
                    },
                ],
            ),
        ]
    )
