"""ROS 2 node: YOLO (ultralytics / TensorRT on the Jetson GPU) camera detector.

Operational Perception Start always launches this node with a required registry model.
All models in `vehicle_data/models/registry.yaml` are loaded at startup; exactly one runs
at a time (`active_model`). Start pins it; missions may switch (see `model_select.py`).
The node rejects unknown or failed models so a mission can never silently run the wrong network.

Parameters (read-only, from the registry): `loaded_models`, `registry_file`.
Subscribes:
  - /front/image_raw                 (sensor_msgs/msg/Image, rgb8 or bgr8)
Publishes:
  - /perception/camera_detections_2d (std_msgs/msg/Float64MultiArray via `wire.encode_detections_2d`)

HSV (`vision_detector_node`) is CLI/lab only and shares this topic shape when launched manually.
A missing registry or torch/ultralytics leaves the node idle and logs why instead of crashing
the perception launch.
"""

from __future__ import annotations

import time
from typing import Optional

try:
    import rclpy
    from rcl_interfaces.msg import ParameterDescriptor, ParameterType, SetParametersResult
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Image
    from std_msgs.msg import Float64MultiArray
except ImportError:
    rclpy = None  # type: ignore[assignment]
    ParameterDescriptor = ParameterType = SetParametersResult = None  # type: ignore[assignment,misc]
    Parameter = None  # type: ignore[assignment,misc]
    Image = Float64MultiArray = None  # type: ignore[assignment,misc]
    QoSProfile = HistoryPolicy = ReliabilityPolicy = None  # type: ignore[assignment,misc]
    Node = object  # type: ignore[assignment,misc]

from . import spin_node
from ..model_registry import ModelSpec, load_registry
from ..pose_sync import stamp_to_sec
from ..wire import encode_detections_2d
from ..yolo import ModelBank, YoloDetector, boxes_to_detections, image_msg_to_bgr, load_detector


class YoloDetectorNode(Node):
    def __init__(self) -> None:
        super().__init__("yolo_detector_node")
        loose = ParameterDescriptor(dynamic_typing=True)

        self.declare_parameter("image_topic", "/front/image_raw")
        self.declare_parameter("detections_topic", "/perception/camera_detections_2d")
        self.declare_parameter("enabled", True, loose)
        self.declare_parameter("registry_file", "")  # vehicle_data/models/registry.yaml
        self.declare_parameter("device", "0")  # CUDA device index, or "cpu"
        self.declare_parameter("half", True, loose)  # FP16 (ignored on cpu)
        self.declare_parameter("max_rate_hz", 10.0, loose)  # cap GPU load; 0 = every frame

        p = lambda name: self.get_parameter(name).value
        self._enabled = bool(p("enabled"))
        self._device = str(p("device"))
        self._half = bool(p("half"))
        self._min_period = 1.0 / float(p("max_rate_hz")) if float(p("max_rate_hz")) > 0 else 0.0
        self._last_infer = 0.0

        self._bank: Optional[ModelBank] = None
        self._registry_error = ""
        try:
            registry = load_registry(str(p("registry_file")))
        except Exception as exc:  # missing/invalid registry: stay idle, explain why
            self._registry_error = str(exc)
            self.get_logger().error(f"YOLO detector idle: {exc}")
        else:
            self._bank = ModelBank(registry, self._make_detector)
            t0 = time.monotonic()
            self._bank.load_all()
            for name, err in self._bank.errors.items():
                self.get_logger().error(f"YOLO model '{name}' not loaded: {err}")
            self.get_logger().info(
                f"YOLO models loaded {self._bank.loaded} from {registry.path} "
                f"(startup {time.monotonic() - t0:.1f}s)"
            )

        loaded = self._bank.loaded if self._bank else []
        self.declare_parameter(
            "loaded_models",
            loaded,
            ParameterDescriptor(
                type=ParameterType.PARAMETER_STRING_ARRAY,
                read_only=True,
                description="Models loaded at startup (a mission must pick one of these)",
            ),
        )
        self.declare_parameter(
            "active_model",
            "",
            ParameterDescriptor(
                type=ParameterType.PARAMETER_STRING,
                description="Registry model to run ('' = none). Set by the mission at startup.",
            ),
        )
        self.add_on_set_parameters_callback(self._on_set_parameters)
        initial = str(p("active_model"))
        if initial:
            try:
                self._activate(initial)
            except Exception as exc:
                # Keep the parameter honest: report 'none' rather than a model that is not running.
                self.get_logger().error(f"initial active_model rejected: {exc}")
                self.set_parameters([Parameter("active_model", Parameter.Type.STRING, "")])

        self._pub = self.create_publisher(Float64MultiArray, str(p("detections_topic")), 10)
        # Depth 1: always infer on the newest frame, never on a backlog.
        qos = QoSProfile(
            depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT
        )
        self.create_subscription(Image, str(p("image_topic")), self._on_image, qos)

    def _make_detector(self, spec: ModelSpec) -> YoloDetector:
        return load_detector(spec, device=self._device, half=self._half)

    def _on_set_parameters(self, params):
        for prm in params:
            if prm.name != "active_model":
                continue
            try:
                self._activate(str(prm.value))
            except Exception as exc:
                return SetParametersResult(successful=False, reason=str(exc))
        return SetParametersResult(successful=True)

    def _activate(self, name: str) -> None:
        if self._bank is None:
            if not name:
                return
            raise RuntimeError(f"no model registry loaded: {self._registry_error}")
        self._bank.activate(name)
        if name:
            spec = self._bank.current()[0]
            self.get_logger().info(f"active model: {name} (classes {dict(spec.classes)})")
        else:
            self.get_logger().info("active model: none (camera detections paused)")

    def _on_image(self, msg: Image) -> None:
        if not self._enabled or self._bank is None:
            return
        current = self._bank.current()
        if current is None:
            return
        spec, det = current
        now = time.monotonic()
        if now - self._last_infer < self._min_period:
            return
        self._last_infer = now
        w, h = int(msg.width), int(msg.height)
        bgr = image_msg_to_bgr(msg.data, w, h, int(msg.step), str(msg.encoding))
        if bgr is None:
            self.get_logger().warn(
                f"Unsupported image '{msg.encoding}' {w}x{h} (expected rgb8/bgr8).",
                throttle_duration_sec=10.0,
            )
            return
        t = stamp_to_sec(msg.header.stamp, self.get_clock().now().nanoseconds * 1e-9)
        xyxy, conf, cls = det.infer_bgr(bgr)
        dets = boxes_to_detections(xyxy, conf, cls, det.names, spec.classes, t, w, h, spec.conf_threshold)
        self.get_logger().debug(f"{len(dets)} detections in {1e3 * (time.monotonic() - now):.0f} ms")
        if dets:
            out = Float64MultiArray()
            out.data = encode_detections_2d(t, w, h, dets)
            self._pub.publish(out)


def main(args=None) -> None:
    spin_node(YoloDetectorNode, args)


if __name__ == "__main__":
    main()
