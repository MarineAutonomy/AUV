import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory("auv_perception"),
        "config",
        "perception_default.yaml",
    )
    params_file = LaunchConfiguration("params_file")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "params_file",
                default_value=default_params,
                description="Shared perception parameters YAML",
            ),
            Node(
                package="auv_perception",
                executable="ping360_processor_node",
                name="ping360_processor_node",
                output="screen",
                parameters=[params_file],
            ),
            Node(
                package="auv_perception",
                executable="frontscan_processor_node",
                name="frontscan_processor_node",
                output="screen",
                parameters=[params_file],
            ),
            Node(
                package="auv_perception",
                executable="vision_detector_node",
                name="vision_detector_node",
                output="screen",
                parameters=[params_file],
            ),
            Node(
                package="auv_perception",
                executable="world_tracker_node",
                name="world_tracker_node",
                output="screen",
                parameters=[params_file],
            ),
        ]
    )
