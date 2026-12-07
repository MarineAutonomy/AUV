"""ROS 2 node: 2D visual target detector on `/front/image_raw` (`rgb8`).

Provides configurable HSV color segmentation out of the box (both single-object mode
for buoys/flares/bins and two-post mode for gates), while sharing the exact same output
topic `/perception/camera_detections_2d` that an external YOLO or AprilTag node can publish.
"""

from __future__ import annotations

from typing import List

try:
    import rclpy
    from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image
    from std_msgs.msg import Float64MultiArray
except ImportError:
    rclpy = None  # type: ignore[assignment]
    ParameterDescriptor = SetParametersResult = Image = Float64MultiArray = None  # type: ignore[assignment,misc]
    qos_profile_sensor_data = None  # type: ignore[assignment]
    Node = object  # type: ignore[assignment,misc]

from ..vision import HsvClassSpec, detect_hsv_targets_rgb8
from ..wire import encode_detections_2d


class VisionDetectorNode(Node):
    def __init__(self) -> None:
        super().__init__("vision_detector_node")
        loose = ParameterDescriptor(dynamic_typing=True)

        self.declare_parameter("image_topic", "/front/image_raw")
        self.declare_parameter("detections_topic", "/perception/camera_detections_2d")
        self.declare_parameter("enabled", True, loose)
        self.declare_parameter("downsample", 2, loose)

        # Parallel arrays defining HSV target classes (class_id 1 = default orange/red target):
        self.declare_parameter("class_ids", [1], loose)
        self.declare_parameter("hue_min_deg", [5.0], loose)
        self.declare_parameter("hue_max_deg", [35.0], loose)
        self.declare_parameter("sat_min", [0.40], loose)
        self.declare_parameter("val_min", [0.25], loose)
        self.declare_parameter("min_area_px", [150], loose)
        self.declare_parameter("pair_posts_mode", [False], loose)

        self._enabled = bool(self.get_parameter("enabled").value)
        self._downsample = max(1, int(self.get_parameter("downsample").value))
        self._specs = self._build_specs()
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

    def _build_specs(self, overrides: dict | None = None) -> List[HsvClassSpec]:
        ov = overrides or {}
        p = lambda name: list(ov[name] if name in ov else self.get_parameter(name).value)
        cids = p("class_ids")
        hmins = p("hue_min_deg")
        hmaxs = p("hue_max_deg")
        smins = p("sat_min")
        vmins = p("val_min")
        areas = p("min_area_px")
        pairs = p("pair_posts_mode")
        n = min(len(cids), len(hmins), len(hmaxs), len(smins), len(vmins), len(areas), len(pairs))
        return [
            HsvClassSpec(
                class_id=int(cids[i]),
                hue_min_deg=float(hmins[i]),
                hue_max_deg=float(hmaxs[i]),
                sat_min=float(smins[i]),
                val_min=float(vmins[i]),
                min_area_px=int(areas[i]),
                pair_posts_mode=bool(pairs[i]),
            )
            for i in range(n)
        ]

    def _on_params(self, params):
        ov = {pr.name: pr.value for pr in params}
        if "enabled" in ov:
            self._enabled = bool(ov["enabled"])
        if "downsample" in ov:
            self._downsample = max(1, int(ov["downsample"]))
        spec_keys = {
            "class_ids",
            "hue_min_deg",
            "hue_max_deg",
            "sat_min",
            "val_min",
            "min_area_px",
            "pair_posts_mode",
        }
        if spec_keys.intersection(ov):
            self._specs = self._build_specs(ov)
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
            import numpy as np

            if len(raw) < w * h * 3:
                return
            arr = np.frombuffer(raw, dtype=np.uint8, count=w * h * 3).reshape((h, w, 3))
            rgb_bytes = arr[:, :, ::-1].tobytes()
        else:
            self.get_logger().warn(
                f"Unsupported image encoding '{msg.encoding}' (expected rgb8/bgr8).",
                throttle_duration_sec=10.0,
            )
            return
        now_s = self.get_clock().now().nanoseconds * 1e-9
        sec = float(msg.header.stamp.sec) + 1e-9 * float(msg.header.stamp.nanosec)
        t = sec if sec > 0.0 else now_s

        dets = detect_hsv_targets_rgb8(
            rgb_bytes=rgb_bytes,
            width=w,
            height=h,
            stamp=t,
            specs=self._specs,
            downsample=self._downsample,
        )
        if dets:
            out = Float64MultiArray()
            out.data = encode_detections_2d(t, int(msg.width), int(msg.height), dets)
            self._pub.publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = VisionDetectorNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
