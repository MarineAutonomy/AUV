import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# agnostic = class-agnostic camera proposals (class_id=0), no YOLO required.
# yolo = YOLO + agnostic (unknown + known). both = legacy hsv+yolo (also +agnostic).
CAMERA_DETECTORS = ("hsv", "yolo", "both", "agnostic", "none")


def _nodes(context):
    params_file = LaunchConfiguration("params_file").perform(context)
    detector = LaunchConfiguration("camera_detector").perform(context).strip().lower()
    camera_model = LaunchConfiguration("camera_model").perform(context).strip()
    if detector not in CAMERA_DETECTORS:
        raise RuntimeError(f"camera_detector must be one of {CAMERA_DETECTORS}, got {detector!r}")
    if camera_model and detector not in ("yolo", "both"):
        raise RuntimeError("camera_model needs camera_detector:=yolo or both")
    if detector in ("yolo", "both") and not camera_model:
        raise RuntimeError("camera_model is required when camera_detector is yolo or both")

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
        # Missions may still switch active_model at run time; start always pins one.
        nodes.append(node("yolo_detector_node", {"active_model": camera_model}))
    # Class-agnostic proposals whenever any camera path is active (not none).
    if detector != "none":
        nodes.append(node("agnostic_detector_node"))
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
                default_value="yolo",
                description="Camera detector: yolo (+ agnostic), agnostic (no model), "
                "hsv | both | none for CLI/lab.",
            ),
            DeclareLaunchArgument(
                "camera_model",
                default_value="",
                description="Registry model name; required when camera_detector is yolo or both",
            ),
            OpaqueFunction(function=_nodes),
        ]
    )
