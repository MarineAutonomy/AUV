import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

CAMERA_DETECTORS = ("hsv", "yolo", "both", "none")


def _nodes(context):
    params_file = LaunchConfiguration("params_file").perform(context)
    detector = LaunchConfiguration("camera_detector").perform(context).strip().lower()
    camera_model = LaunchConfiguration("camera_model").perform(context).strip()
    if detector not in CAMERA_DETECTORS:
        raise RuntimeError(f"camera_detector must be one of {CAMERA_DETECTORS}, got {detector!r}")
    if camera_model and detector not in ("yolo", "both"):
        raise RuntimeError("camera_model needs camera_detector:=yolo or both")

    def node(executable, extra=None):
        return Node(
            package="auv_perception",
            executable=executable,
            name=executable,
            output="screen",
            parameters=[params_file] + ([extra] if extra else []),
        )

    nodes = [node("ping360_processor_node"), node("frontscan_processor_node")]
    if detector in ("hsv", "both"):
        nodes.append(node("vision_detector_node"))
    if detector in ("yolo", "both"):
        # camera_model only sets the start-up model; missions can still switch it at run time
        nodes.append(node("yolo_detector_node", {"active_model": camera_model} if camera_model else None))
    nodes.append(node("world_tracker_node"))
    return nodes


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory("auv_perception"),
        "config",
        "perception_default.yaml",
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "params_file",
                default_value=default_params,
                description="Shared perception parameters YAML",
            ),
            DeclareLaunchArgument(
                "camera_detector",
                default_value="hsv",
                description="Camera detector: hsv | yolo | both | none "
                "(both publish to /perception/camera_detections_2d)",
            ),
            DeclareLaunchArgument(
                "camera_model",
                default_value="",
                description="Registry model to start with; '' = none until a mission sets it",
            ),
            OpaqueFunction(function=_nodes),
        ]
    )
