import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory("auv_safety"),
        "config",
        "safety_default.yaml",
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "params_file",
                default_value=default_params,
                description="Safety supervisor parameters YAML",
            ),
            Node(
                package="auv_safety",
                executable="safety_supervisor_node",
                name="safety_supervisor_node",
                output="screen",
                parameters=[LaunchConfiguration("params_file")],
            ),
        ]
    )
