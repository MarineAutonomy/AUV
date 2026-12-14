"""ROS 2 node: class-agnostic camera proposals → `/perception/camera_detections_2d`.

Publishes Detection2D with class_id=0 (unknown). Shares the detections topic with YOLO/HSV
so the world tracker can confirm Ping360 contacts without a trained model.
"""
from __future__ import annotations

try:
    import rclpy
    from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image
    from std_msgs.msg import Float64MultiArray
except ImportError:
    rclpy = None  # type: ignore[assignment]
    ParameterDescriptor = SetParametersResult = None  # type: ignore[assignment,misc]
    Image = Float64MultiArray = None  # type: ignore[assignment,misc]
    qos_profile_sensor_data = None  # type: ignore[assignment]
    Node = object  # type: ignore[assignment,misc]

from . import spin_node
from ..agnostic import AgnosticConfig, detect_agnostic_targets_rgb8
from ..pose_sync import stamp_to_sec
from ..wire import encode_detections_2d


class AgnosticDetectorNode(Node):
    def __init__(self) -> None:
        super().__init__("agnostic_detector_node")
        loose = ParameterDescriptor(dynamic_typing=True)

        self.declare_parameter("image_topic", "/front/image_raw")
        self.declare_parameter("detections_topic", "/perception/camera_detections_2d")
        self.declare_parameter("enabled", True, loose)
        self.declare_parameter("downsample", 2, loose)
        self.declare_parameter("backend", "auto")
        self.declare_parameter("morph_close_px", 3, loose)
        self.declare_parameter("morph_open_px", 1, loose)
        self.declare_parameter("min_area_px", 220, loose)
        self.declare_parameter("max_detections", 8, loose)
        self.declare_parameter("contrast_thresh", 22.0, loose)
        self.declare_parameter("border_frac", 0.06, loose)

        self._enabled = bool(self.get_parameter("enabled").value)
        self._backend = str(self.get_parameter("backend").value)
        self._cfg = self._build_cfg()
        self.add_on_set_parameters_callback(self._on_params)

        self._pub = self.create_publisher(
            Float64MultiArray,
            str(self.get_parameter("detections_topic").value),
            10,
        )
        self.create_subscription(
            Image,
            str(self.get_parameter("image_topic").value),
            self._on_image,
            qos_profile_sensor_data if qos_profile_sensor_data is not None else 5,
        )
        self.get_logger().info(
            "agnostic camera proposals up (class_id=0) → "
            f"{self.get_parameter('detections_topic').value}"
        )

    def _build_cfg(self) -> AgnosticConfig:
        p = self.get_parameter
        return AgnosticConfig(
            downsample=max(1, int(p("downsample").value)),
            morph_close_px=max(0, int(p("morph_close_px").value)),
            morph_open_px=max(0, int(p("morph_open_px").value)),
            min_area_px=max(20, int(p("min_area_px").value)),
            max_detections=max(1, int(p("max_detections").value)),
            contrast_thresh=float(p("contrast_thresh").value),
            border_frac=float(p("border_frac").value),
        )

    def _on_params(self, params):
        ov = {pr.name: pr.value for pr in params}
        if "enabled" in ov:
            self._enabled = bool(ov["enabled"])
        if "backend" in ov:
            self._backend = str(ov["backend"])
        keys = {
            "downsample",
            "morph_close_px",
            "morph_open_px",
            "min_area_px",
            "max_detections",
            "contrast_thresh",
            "border_frac",
        }
        if keys.intersection(ov):
            self._cfg = self._build_cfg()
        return SetParametersResult(successful=True)

    def _on_image(self, msg: Image) -> None:
        if not self._enabled:
            return
        enc = str(msg.encoding).lower()
        w, h = int(msg.width), int(msg.height)
        raw = bytes(msg.data)
        if enc == "rgb8":
            rgb_bytes = raw
        elif enc == "bgr8":
            if len(raw) < w * h * 3:
                return
            import numpy as np

            bgr = np.frombuffer(raw, dtype=np.uint8, count=w * h * 3).reshape((h, w, 3))
            rgb_bytes = bgr[:, :, ::-1].tobytes()
        else:
            return
        stamp = stamp_to_sec(msg.header.stamp, 0.0) if msg.header.stamp else 0.0
        dets = detect_agnostic_targets_rgb8(
            rgb_bytes,
            w,
            h,
            stamp=stamp,
            cfg=self._cfg,
            backend=self._backend,
        )
        out = Float64MultiArray()
        out.data = encode_detections_2d(stamp if stamp > 0 else 0.0, w, h, dets)
        self._pub.publish(out)


def main(args=None) -> None:
    spin_node(AgnosticDetectorNode, args)


if __name__ == "__main__":
    main()
