from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    cfg = os.path.join(
        get_package_share_directory("auv_3d_fossen_control"),
        "config",
        "fossen_vertical_default.yaml",
    )
    return LaunchDescription(
        [
            Node(
                package="auv_3d_fossen_control",
                executable="controller_fossen",
                name="controller_fossen",
                output="screen",
                parameters=[cfg],
            ),
            Node(
                package="auv_3d_fossen_control",
                executable="thruster_allocator_fossen",
                name="thruster_allocator_fossen",
                output="screen",
                parameters=[cfg],
            ),
        ]
    )
