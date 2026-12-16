import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_flag(context, name):
    return LaunchConfiguration(name).perform(context).lower() in (
        "1",
        "true",
        "yes",
        "on",
    )


def validate_controller_selection(context):
    angle_enabled = launch_flag(context, "start_angle_controller")
    heading_enabled = launch_flag(context, "start_heading_hold_controller")
    if angle_enabled and heading_enabled:
        raise RuntimeError(
            "Turn-angle and heading-hold controllers both publish "
            "/cmd_vel_target; enable only one."
        )
    return []


def generate_launch_description():
    share = get_package_share_directory("snow_robot_control")
    default_config = os.path.join(share, "config", "yaw_rate_controller.yaml")
    default_angle_config = os.path.join(
        share, "config", "turn_angle_controller.yaml"
    )
    default_heading_config = os.path.join(
        share, "config", "heading_hold_controller.yaml"
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "control_config",
                default_value=default_config,
            ),
            DeclareLaunchArgument(
                "start_angle_controller",
                default_value="false",
            ),
            DeclareLaunchArgument(
                "angle_control_config",
                default_value=default_angle_config,
            ),
            DeclareLaunchArgument(
                "start_heading_hold_controller",
                default_value="false",
            ),
            DeclareLaunchArgument(
                "heading_control_config",
                default_value=default_heading_config,
            ),
            OpaqueFunction(function=validate_controller_selection),
            Node(
                package="snow_robot_control",
                executable="yaw_rate_controller_node",
                name="yaw_rate_controller_node",
                output="screen",
                parameters=[LaunchConfiguration("control_config")],
            ),
            Node(
                package="snow_robot_control",
                executable="turn_angle_controller_node",
                name="turn_angle_controller_node",
                output="screen",
                condition=IfCondition(
                    LaunchConfiguration("start_angle_controller")
                ),
                parameters=[LaunchConfiguration("angle_control_config")],
            ),
            Node(
                package="snow_robot_control",
                executable="heading_hold_controller_node",
                name="heading_hold_controller_node",
                output="screen",
                condition=IfCondition(
                    LaunchConfiguration("start_heading_hold_controller")
                ),
                parameters=[LaunchConfiguration("heading_control_config")],
            ),
        ]
    )
