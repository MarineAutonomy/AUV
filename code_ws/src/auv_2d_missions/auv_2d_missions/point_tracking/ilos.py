import rclpy

from auv_2d_missions.point_tracking.core import PointTracking2d


class PointTrackingMission2dIlos(PointTracking2d):
    """2D point tracking with Integral LOS guidance."""

    def __init__(self) -> None:
        super().__init__("point_tracking_mission_2d_ilos", "point_tracking_2d_ilos", integral=True)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PointTrackingMission2dIlos()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
