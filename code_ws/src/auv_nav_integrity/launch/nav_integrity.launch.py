import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory("auv_nav_integrity"),
        "config",
        "nav_integrity_default.yaml",
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "params_file",
                default_value=default_params,
                description="Nav integrity parameters YAML",
            ),
            Node(
                package="auv_nav_integrity",
                executable="nav_integrity_node",
                name="nav_integrity_node",
                output="screen",
                parameters=[LaunchConfiguration("params_file")],
            ),
        ]
    )
