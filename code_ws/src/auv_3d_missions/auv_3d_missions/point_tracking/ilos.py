"""3D ILOS point tracking for auv_3d_pid_control (see point_tracking.core)."""

import rclpy

from auv_3d_missions.point_tracking.core import PointTracking3d


class PointTrackingMission3dIlos(PointTracking3d):
    """3D point tracking with Integral LOS guidance."""

    def __init__(self) -> None:
        super().__init__("point_tracking_mission_3d_ilos", "point_tracking_3d_ilos", integral=True)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PointTrackingMission3dIlos()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
