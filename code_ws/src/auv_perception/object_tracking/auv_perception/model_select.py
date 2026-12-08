"""Mission side of the model registry: ask the always-running YOLO perception node for a model.

Perception Start (GUI/agent) already pins a YOLO registry model. A mission that consumes
camera detections (gate, object tracking) declares `camera_model` and `camera_class_name`
and may switch the active model. At startup it:
  1. reads the registry path from the YOLO node (single source of truth),
  2. checks the model is registered and loaded there, and resolves the class to a class_id,
  3. sets the YOLO node's `active_model` and reads it back.
Any failure raises RuntimeError, so the mission refuses to start instead of running blind.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, List

import rclpy

from .model_registry import load_registry

DETECTOR_NODE = "/yolo_detector_node"
SERVICE_TIMEOUT_S = 5.0


@dataclass(frozen=True)
class CameraModelChoice:
    model: str
    class_id: int  # -1 = any class (only when no class name was given)


def _call(node: Any, client: Any, request: Any, timeout_s: float, what: str) -> Any:
    if not client.wait_for_service(timeout_sec=timeout_s):
        raise RuntimeError(
            f"{what}: {DETECTOR_NODE} is not running. Start perception first, e.g. "
            f"`ros2 launch auv_perception perception.launch.py "
            f"camera_detector:=yolo camera_model:=<registry_name>`"
        )
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout_s)
    if not future.done() or future.result() is None:
        raise RuntimeError(f"{what}: no answer from {DETECTOR_NODE} within {timeout_s:.0f} s")
    return future.result()


def _get_parameter(node: Any, name: str) -> Any:
    from rcl_interfaces.srv import GetParameters
    from rclpy.parameter import parameter_value_to_python

    client = node.create_client(GetParameters, f"{DETECTOR_NODE}/get_parameters")
    try:
        req = GetParameters.Request(names=[name])
        resp = _call(node, client, req, SERVICE_TIMEOUT_S, f"read '{name}'")
    finally:
        node.destroy_client(client)
    if not resp.values:
        raise RuntimeError(f"{DETECTOR_NODE} did not return '{name}'")
    return parameter_value_to_python(resp.values[0])


def _set_parameter(node: Any, name: str, value: str) -> None:
    from rcl_interfaces.srv import SetParameters
    from rclpy.parameter import Parameter

    client = node.create_client(SetParameters, f"{DETECTOR_NODE}/set_parameters")
    try:
        req = SetParameters.Request(
            parameters=[Parameter(name, Parameter.Type.STRING, value).to_parameter_msg()]
        )
        resp = _call(node, client, req, SERVICE_TIMEOUT_S, f"set '{name}={value}'")
    finally:
        node.destroy_client(client)
    result = resp.results[0]
    if not result.successful:
        raise RuntimeError(f"{DETECTOR_NODE} rejected {name}={value!r}: {result.reason}")


def select_camera_model(node: Any, model: str, class_name: str = "") -> CameraModelChoice:
    """Make perception run `model` and return the class_id for `class_name` (-1 if none given)."""
    if not model:
        raise RuntimeError("select_camera_model needs a model name")
    registry_path = str(_get_parameter(node, "registry_file") or "")
    if not registry_path:
        raise RuntimeError(f"{DETECTOR_NODE} has no registry_file parameter (is it the perception node?)")
    registry = load_registry(registry_path)
    try:
        spec = registry.get(model)
        class_id = spec.class_id(class_name) if class_name else -1
    except KeyError as exc:  # message already names the registered models / labels
        raise RuntimeError(str(exc.args[0])) from None

    loaded: List[str] = list(_get_parameter(node, "loaded_models") or [])
    if model not in loaded:
        raise RuntimeError(
            f"model '{model}' is registered but {DETECTOR_NODE} did not load it "
            f"(loaded: {loaded}). Check the perception log for 'YOLO model ... not loaded'."
        )
    _set_parameter(node, "active_model", model)
    active = str(_get_parameter(node, "active_model") or "")
    if active != model:
        raise RuntimeError(f"{DETECTOR_NODE} is running {active!r}, expected {model!r}")
    node.get_logger().info(f"camera model: {model} (class '{class_name or 'any'}' -> id {class_id})")
    return CameraModelChoice(model=model, class_id=class_id)
