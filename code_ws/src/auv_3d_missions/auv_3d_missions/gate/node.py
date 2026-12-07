"""ROS 2 Gate Mission node: gate estimation + state machine, on top of `auv_perception`.

Consumes only task-agnostic `auv_perception` outputs (like missions consuming odometry):
  - navigation/odometry            (nav_msgs/msg/Odometry)
  - /perception/sonar_clusters     (Float64MultiArray: NED acoustic reflectors)
  - /perception/camera_rays        (Float64MultiArray: NED camera bearing rays)
  - /perception/range_rays         (Float64MultiArray: Frontscan forward range beam)

Gate-specific logic (post pairing, pass-through normal, open corridor) runs here in
`GateAssembler`, then `GateMissionCore` drives the controller:
  - /guidance/pose_reference       [x_ref, y_ref, z_ref, roll, pitch, yaw]
  - /guidance/depth_reference      [z_ref, roll, pitch, yaw]
  - /guidance/xy_enable            Bool
  - /mission/status                String
  - /mission/gate_estimate         Float64MultiArray [t, N, E, D, yaw_deg, conf, clear, frozen]
"""

from __future__ import annotations

from typing import Optional

try:
    import rclpy
    from nav_msgs.msg import Odometry
    from rcl_interfaces.msg import ParameterDescriptor
    from rclpy.node import Node
    from std_msgs.msg import Bool, Float64MultiArray, String
except ImportError:
    rclpy = None  # type: ignore[assignment]
    Odometry = ParameterDescriptor = None  # type: ignore[assignment,misc]
    Node = object  # type: ignore[assignment,misc]
    Bool = Float64MultiArray = String = None  # type: ignore[assignment,misc]

import math

from auv_perception.model_select import select_camera_model
from auv_perception.pose_sync import PoseHistoryBuffer, TimedPose, euler_from_quat
from auv_perception.wire import decode_camera_rays, decode_range_ray, decode_sonar_clusters

from .assembler import GateAssembler, GateAssemblerConfig
from .mission_core import GateMissionCore, GateMissionParams


class GateMission3dNode(Node):
    def __init__(self) -> None:
        super().__init__("gate_mission_3d")
        loose = ParameterDescriptor(dynamic_typing=True)

        self.declare_parameter("odom_topic", "navigation/odometry")
        self.declare_parameter("sonar_clusters_topic", "/perception/sonar_clusters")
        self.declare_parameter("camera_rays_topic", "/perception/camera_rays")
        self.declare_parameter("range_rays_topic", "/perception/range_rays")
        self.declare_parameter("pose_reference_topic", "/guidance/pose_reference")
        self.declare_parameter("depth_reference_topic", "/guidance/depth_reference")
        self.declare_parameter("xy_enable_topic", "/guidance/xy_enable")
        self.declare_parameter("status_topic", "/mission/status")
        self.declare_parameter("gate_estimate_topic", "/mission/gate_estimate")

        # Camera model from vehicle_data/models/registry.yaml; the gate class id comes from that entry.
        self.declare_parameter("camera_model", "")
        self.declare_parameter("camera_class_name", "gate")

        # Gate geometry (update once the exact gate spec is known):
        self.declare_parameter("gate_width_m", 1.50, loose)
        self.declare_parameter("gate_width_tol_m", 0.35, loose)

        self.declare_parameter("search_depth_m", 1.00, loose)
        self.declare_parameter("search_heading_deg", 0.0, loose)
        self.declare_parameter("search_speed_mps", 0.10, loose)
        self.declare_parameter("max_search_distance_m", 8.0, loose)
        self.declare_parameter("search_sweep_deg", 25.0, loose)
        self.declare_parameter("search_timeout_s", 60.0, loose)
        self.declare_parameter("standoff_distance_m", 2.50, loose)
        self.declare_parameter("approach_speed_mps", 0.18, loose)
        self.declare_parameter("dive_speed_mps", 0.15, loose)
        self.declare_parameter("transit_speed_mps", 0.20, loose)
        self.declare_parameter("exit_distance_m", 1.80, loose)
        self.declare_parameter("require_corridor_clear", True, loose)

        p = lambda name: self.get_parameter(name).value
        search_d = float(p("search_depth_m"))

        # Refuses to start unless perception is running and has loaded this mission's model.
        model = str(p("camera_model")).strip()
        if not model:
            raise RuntimeError("gate_mission_3d needs camera_model (a model name in vehicle_data/models/registry.yaml)")
        choice = select_camera_model(self, model, str(p("camera_class_name")).strip())
        if choice.class_id < 0:
            raise RuntimeError("gate_mission_3d needs camera_class_name (the gate label in the model)")

        self._pose_buf = PoseHistoryBuffer(max_samples=2000, max_slop_s=0.35)
        self._assembler = GateAssembler(
            GateAssemblerConfig(
                gate_width_m=float(p("gate_width_m")),
                width_tol_m=float(p("gate_width_tol_m")),
                nominal_depth_m=search_d,
                gate_class_id=choice.class_id,
            )
        )
        self._mission = GateMissionCore(
            GateMissionParams(
                search_depth_m=search_d,
                search_heading_deg=float(p("search_heading_deg")),
                search_speed_mps=float(p("search_speed_mps")),
                max_search_distance_m=float(p("max_search_distance_m")),
                search_sweep_deg=float(p("search_sweep_deg")),
                search_timeout_s=float(p("search_timeout_s")),
                standoff_distance_m=float(p("standoff_distance_m")),
                approach_speed_mps=float(p("approach_speed_mps")),
                dive_speed_mps=float(p("dive_speed_mps")),
                transit_speed_mps=float(p("transit_speed_mps")),
                exit_distance_m=float(p("exit_distance_m")),
                require_corridor_clear=bool(p("require_corridor_clear")),
            )
        )
        self._last_timer_s: Optional[float] = None

        self._pose_pub = self.create_publisher(
            Float64MultiArray, str(p("pose_reference_topic")), 10
        )
        self._depth_pub = self.create_publisher(
            Float64MultiArray, str(p("depth_reference_topic")), 10
        )
        self._xy_pub = self.create_publisher(Bool, str(p("xy_enable_topic")), 10)
        self._status_pub = self.create_publisher(String, str(p("status_topic")), 10)
        self._est_pub = self.create_publisher(
            Float64MultiArray, str(p("gate_estimate_topic")), 10
        )

        self.create_subscription(Odometry, str(p("odom_topic")), self._on_odom, 20)
        self.create_subscription(
            Float64MultiArray, str(p("sonar_clusters_topic")), self._on_clusters, 10
        )
        self.create_subscription(
            Float64MultiArray, str(p("camera_rays_topic")), self._on_camera_rays, 10
        )
        self.create_subscription(
            Float64MultiArray, str(p("range_rays_topic")), self._on_range_ray, 10
        )
        self.create_timer(0.05, self._on_timer)

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _pose_at(self, t: float) -> Optional[TimedPose]:
        return self._pose_buf.at(t) or self._pose_buf.latest

    def _on_odom(self, msg: Odometry) -> None:
        sec = float(msg.header.stamp.sec) + 1e-9 * float(msg.header.stamp.nanosec)
        t = sec if sec > 0.0 else self._now_sec()
        q = msg.pose.pose.orientation
        r, pt, y = euler_from_quat(float(q.x), float(q.y), float(q.z), float(q.w))
        self._pose_buf.push(
            TimedPose(
                t=t,
                x=float(msg.pose.pose.position.x),
                y=float(msg.pose.pose.position.y),
                z=float(msg.pose.pose.position.z),
                roll=r,
                pitch=pt,
                yaw=y,
            )
        )

    def _on_clusters(self, msg: Float64MultiArray) -> None:
        stamp, clusters = decode_sonar_clusters(msg.data)
        pose = self._pose_at(stamp)
        if clusters and pose is not None:
            self._assembler.update_clusters(stamp, clusters, pose)

    def _on_camera_rays(self, msg: Float64MultiArray) -> None:
        for ray in decode_camera_rays(msg.data):
            pose = self._pose_at(ray.t)
            if pose is not None:
                self._assembler.update_camera_ray(ray, pose)

    def _on_range_ray(self, msg: Float64MultiArray) -> None:
        rr = decode_range_ray(msg.data)
        pose = self._pose_at(rr.t) if rr is not None else None
        if rr is not None and pose is not None:
            self._assembler.update_range_ray(rr, pose)

    def _on_timer(self) -> None:
        latest = self._pose_buf.latest
        if latest is None:
            return
        now_s = self._now_sec()
        if (now_s - latest.t) > 2.0:
            self.get_logger().warn(
                f"Odometry stale by {now_s - latest.t:.2f}s; holding references.",
                throttle_duration_sec=5.0,
            )
            return
        dt = 0.05 if self._last_timer_s is None else (now_s - self._last_timer_s)
        self._last_timer_s = now_s
        if dt <= 0.0 or dt > 0.5:
            dt = 0.05

        pose_now = TimedPose(
            max(latest.t, now_s),
            latest.x,
            latest.y,
            latest.z,
            latest.roll,
            latest.pitch,
            latest.yaw,
        )
        est = self._assembler.step_time(pose_now.t, pose_now)
        step = self._mission.step(pose_now, est, dt)

        pose_msg = Float64MultiArray()
        pose_msg.data = list(step.pose_ref)
        self._pose_pub.publish(pose_msg)

        depth_msg = Float64MultiArray()
        depth_msg.data = list(step.depth_ref)
        self._depth_pub.publish(depth_msg)

        xy_msg = Bool()
        xy_msg.data = bool(step.xy_enable)
        self._xy_pub.publish(xy_msg)

        st_msg = String()
        st_msg.data = step.status
        self._status_pub.publish(st_msg)

        shown = self._mission.locked_gate or est
        if shown is not None:
            est_msg = Float64MultiArray()
            est_msg.data = [
                shown.t,
                shown.center_n,
                shown.center_e,
                shown.center_d,
                math.degrees(shown.normal_yaw),
                shown.confidence,
                1.0 if shown.corridor_clear else 0.0,
                1.0 if shown.frozen else 0.0,
            ]
            self._est_pub.publish(est_msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GateMission3dNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
