from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    default_params_file = os.path.join(
        get_package_share_directory("auv_3d_pid_control"),
        "config",
        "pid_control_default.yaml",
    )
    params_file = LaunchConfiguration("params_file")
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "params_file",
                default_value=default_params_file,
                description="YAML file with controller_pid parameters",
            ),
            Node(
                package="auv_3d_pid_control",
                executable="controller_pid",
                name="controller_pid",
                output="screen",
                parameters=[params_file],
            ),
        ]
    )
