from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    cfg = os.path.join(
        get_package_share_directory("auv_3d_pid_control"),
        "config",
        "pid_control_default.yaml",
    )
    return LaunchDescription(
        [
            Node(
                package="auv_3d_pid_control",
                executable="controller_pid",
                name="controller_pid",
                output="screen",
                parameters=[cfg],
            ),
        ]
    )
