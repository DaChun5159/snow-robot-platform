import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def start_node(context):
    overrides = {}
    port = LaunchConfiguration("port").perform(context)
    rate = LaunchConfiguration("output_rate_hz").perform(context)
    raw = LaunchConfiguration("publish_raw").perform(context)
    if port:
        overrides["port"] = port
    if rate:
        overrides["output_rate_hz"] = float(rate)
    if raw:
        if raw.lower() not in ("true", "false"):
            raise ValueError("publish_raw must be true or false")
        overrides["publish_raw"] = raw.lower() == "true"
    capture = LaunchConfiguration("serial_capture_directory").perform(context)
    if capture:
        overrides["serial_capture_directory"] = capture
    return [Node(
        package="snow_robot_gnss", executable="gnss_node", name="gnss_node",
        output="screen",
        parameters=[LaunchConfiguration("config_file").perform(context), overrides],
    )]

def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory("snow_robot_gnss"), "config", "gnss.yaml"
    )
    return LaunchDescription([
        DeclareLaunchArgument("config_file", default_value=default_config),
        DeclareLaunchArgument("port", default_value="",
                              description="Override YAML port; empty keeps YAML."),
        DeclareLaunchArgument("output_rate_hz", default_value="",
                              description="Override YAML rate; empty keeps YAML."),
        DeclareLaunchArgument("publish_raw", default_value="",
                              description="Override YAML raw output; empty keeps YAML."),
        DeclareLaunchArgument("serial_capture_directory", default_value="",
                              description="Optional bounded byte capture; empty disables it."),
        DeclareLaunchArgument("start_reference", default_value="true"),
        DeclareLaunchArgument("reference_config", default_value=os.path.join(
            get_package_share_directory("snow_robot_gnss"), "config", "reference.yaml")),
        Node(package="snow_robot_gnss", executable="gnss_reference_node",
             name="gnss_reference_node", output="screen",
             condition=IfCondition(LaunchConfiguration("start_reference")),
             parameters=[LaunchConfiguration("reference_config")]),
        OpaqueFunction(function=start_node),
    ])
