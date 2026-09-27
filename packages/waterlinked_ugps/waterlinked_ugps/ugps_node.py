"""ROS 2 node that polls the Water Linked UGPS G2 HTTP API and publishes position."""

from __future__ import annotations

import math
from typing import List, Optional

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
from sensor_msgs.msg import NavSatFix, NavSatStatus
from std_msgs.msg import Bool, Float32

from ugps_msgs.msg import AcousticPosition, GlobalPosition

from waterlinked_ugps.api_client import UgpsApiClient, UgpsApiError


def _as_float_list(values) -> List[float]:
    if values is None:
        return []
    return [float(v) for v in values]


class UgpsNode(Node):
    """Poll UGPS HTTP endpoints and bridge them into ROS topics."""

    def __init__(self) -> None:
        super().__init__('ugps_node')

        self.declare_parameter('ugps_ip', '192.168.194.94')
        self.declare_parameter('ugps_port', 80)
        self.declare_parameter('use_https', False)
        self.declare_parameter('base_url', '')
        self.declare_parameter('rate_hz', 5.0)
        self.declare_parameter('master_rate_hz', 1.0)
        self.declare_parameter('http_timeout_s', 0.5)
        self.declare_parameter('frame_id', 'ugps_master')
        self.declare_parameter('publish_raw', False)
        self.declare_parameter('publish_pose', True)
        self.declare_parameter('pose_z_up', True)
        self.declare_parameter('min_std_m', 0.05)
        self.declare_parameter('external_depth_enable', False)
        self.declare_parameter('external_depth_topic', '/auv/depth')
        self.declare_parameter('external_temp_c', 10.0)
        self.declare_parameter('external_depth_min_period_s', 0.2)

        ugps_ip = self.get_parameter('ugps_ip').get_parameter_value().string_value
        ugps_port = self.get_parameter('ugps_port').get_parameter_value().integer_value
        use_https = self.get_parameter('use_https').get_parameter_value().bool_value
        base_url = self.get_parameter('base_url').get_parameter_value().string_value.strip()
        rate_hz = float(self.get_parameter('rate_hz').value)
        master_rate_hz = float(self.get_parameter('master_rate_hz').value)
        timeout_s = float(self.get_parameter('http_timeout_s').value)

        self.frame_id = self.get_parameter('frame_id').get_parameter_value().string_value
        self.publish_raw = self.get_parameter('publish_raw').get_parameter_value().bool_value
        self.publish_pose = self.get_parameter('publish_pose').get_parameter_value().bool_value
        self.pose_z_up = self.get_parameter('pose_z_up').get_parameter_value().bool_value
        self.min_std_m = float(self.get_parameter('min_std_m').value)
        self.external_depth_enable = (
            self.get_parameter('external_depth_enable').get_parameter_value().bool_value
        )
        self.external_temp_c = float(self.get_parameter('external_temp_c').value)
        self.external_depth_min_period_s = float(
            self.get_parameter('external_depth_min_period_s').value
        )

        if not base_url:
            scheme = 'https' if use_https else 'http'
            if ugps_port in (80, 443):
                base_url = f'{scheme}://{ugps_ip}'
            else:
                base_url = f'{scheme}://{ugps_ip}:{ugps_port}'

        self.base_url = base_url
        self.client = UgpsApiClient(base_url=self.base_url, timeout_s=timeout_s)

        self._connected = False
        self._consecutive_failures = 0
        self._last_external_depth_push = self.get_clock().now()
        self._latest_depth_m: Optional[float] = None

        # Separate callback groups so HTTP timeouts on one poll do not
        # block subscriptions / the other poll (used with MultiThreadedExecutor).
        self._locator_cb_group = MutuallyExclusiveCallbackGroup()
        self._master_cb_group = MutuallyExclusiveCallbackGroup()
        self._depth_cb_group = ReentrantCallbackGroup()

        self.pub_acoustic = self.create_publisher(
            AcousticPosition, '/ugps/acoustic/filtered', 10
        )
        self.pub_global = self.create_publisher(GlobalPosition, '/ugps/global', 10)
        self.pub_master = self.create_publisher(GlobalPosition, '/ugps/master', 10)
        self.pub_navsat = self.create_publisher(NavSatFix, '/ugps/fix', 10)
        self.pub_master_navsat = self.create_publisher(NavSatFix, '/ugps/master/fix', 10)
        self.pub_valid = self.create_publisher(Bool, '/ugps/position_valid', 10)

        self.pub_pose = None
        if self.publish_pose:
            self.pub_pose = self.create_publisher(
                PoseWithCovarianceStamped, '/ugps/pose', 10
            )

        self.pub_raw = None
        if self.publish_raw:
            self.pub_raw = self.create_publisher(
                AcousticPosition, '/ugps/acoustic/raw', 10
            )

        if self.external_depth_enable:
            depth_topic = (
                self.get_parameter('external_depth_topic')
                .get_parameter_value()
                .string_value
            )
            self.create_subscription(
                Float32,
                depth_topic,
                self._depth_cb,
                10,
                callback_group=self._depth_cb_group,
            )
            self.get_logger().info(
                f'External depth enabled; forwarding {depth_topic} -> PUT /api/v1/external/depth'
            )

        rate_hz = max(rate_hz, 0.1)
        master_rate_hz = max(master_rate_hz, 0.1)
        self.create_timer(
            1.0 / rate_hz,
            self._poll_locator,
            callback_group=self._locator_cb_group,
        )
        self.create_timer(
            1.0 / master_rate_hz,
            self._poll_master,
            callback_group=self._master_cb_group,
        )

        self.get_logger().info(f'UGPS base URL: {self.base_url}')
        # One-shot connectivity check in the locator callback group (non-blocking init).
        self._about_timer = self.create_timer(
            0.1,
            self._about_once,
            callback_group=self._locator_cb_group,
        )

    def destroy_node(self) -> bool:
        try:
            self.client.close()
        except Exception:  # noqa: BLE001
            pass
        return super().destroy_node()

    def _about_once(self) -> None:
        self._about_timer.cancel()
        try:
            about = self.client.about()
            self.get_logger().info(f'Connected to UGPS about: {about}')
            self._set_connected(True)
        except UgpsApiError as exc:
            self.get_logger().warning(
                f'Could not reach UGPS at {self.base_url} yet ({exc}). '
                'Will keep retrying.'
            )
            self._set_connected(False)

    def _set_connected(self, connected: bool) -> None:
        if connected and not self._connected:
            self.get_logger().info('UGPS HTTP API reachable')
            self._consecutive_failures = 0
        elif not connected and self._connected:
            self.get_logger().error('Lost contact with UGPS HTTP API')
        self._connected = connected

    def _note_success(self) -> None:
        self._set_connected(True)
        self._consecutive_failures = 0

    def _note_failure(self, context: str, exc: Exception) -> None:
        self._consecutive_failures += 1
        self._set_connected(False)
        # Avoid log spam: first failure, then every 20th.
        if self._consecutive_failures == 1 or self._consecutive_failures % 20 == 0:
            self.get_logger().warning(
                f'{context}: {exc} (failures={self._consecutive_failures})'
            )

    def _depth_cb(self, msg: Float32) -> None:
        # Water Linked depth is positive down; accept absolute depth magnitude.
        depth = abs(float(msg.data))
        self._latest_depth_m = depth

        now = self.get_clock().now()
        elapsed = (now - self._last_external_depth_push).nanoseconds * 1e-9
        if elapsed < self.external_depth_min_period_s:
            return

        try:
            self.client.set_external_depth(depth, self.external_temp_c)
            self._last_external_depth_push = now
            self._note_success()
        except UgpsApiError as exc:
            self._note_failure('external depth PUT failed', exc)

    def _poll_locator(self) -> None:
        stamp = self.get_clock().now().to_msg()

        try:
            acoustic = self.client.acoustic_filtered()
            self._publish_acoustic(
                acoustic, stamp, source='filtered', publisher=self.pub_acoustic
            )
            self._note_success()
        except UgpsApiError as exc:
            self._note_failure('acoustic/filtered GET failed', exc)

        if self.pub_raw is not None:
            try:
                raw = self.client.acoustic_raw()
                self._publish_acoustic(
                    raw, stamp, source='raw', publisher=self.pub_raw
                )
            except UgpsApiError as exc:
                self._note_failure('acoustic/raw GET failed', exc)

        try:
            global_pos = self.client.global_position()
            self._publish_global(
                global_pos,
                stamp,
                source='locator',
                publisher=self.pub_global,
                navsat_publisher=self.pub_navsat,
            )
            self._note_success()
        except UgpsApiError as exc:
            self._note_failure('position/global GET failed', exc)

    def _poll_master(self) -> None:
        stamp = self.get_clock().now().to_msg()
        try:
            master = self.client.master_position()
            self._publish_global(
                master,
                stamp,
                source='master',
                publisher=self.pub_master,
                navsat_publisher=self.pub_master_navsat,
            )
            self._note_success()
        except UgpsApiError as exc:
            self._note_failure('position/master GET failed', exc)

    def _publish_acoustic(
        self,
        data: dict,
        stamp,
        source: str,
        publisher,
    ) -> None:
        msg = AcousticPosition()
        msg.header.stamp = stamp
        msg.header.frame_id = self.frame_id
        msg.x = float(data.get('x', 0.0))
        msg.y = float(data.get('y', 0.0))
        msg.z = float(data.get('z', 0.0))
        msg.std = float(data.get('std', 0.0))
        msg.position_valid = bool(data.get('position_valid', False))
        msg.receiver_distance = _as_float_list(data.get('receiver_distance'))
        msg.receiver_rssi = _as_float_list(data.get('receiver_rssi'))
        msg.receiver_nsd = _as_float_list(data.get('receiver_nsd'))
        msg.receiver_valid = _as_float_list(data.get('receiver_valid'))
        msg.source = source
        publisher.publish(msg)

        if source == 'filtered':
            valid = Bool()
            valid.data = msg.position_valid
            self.pub_valid.publish(valid)

            if self.pub_pose is not None:
                self.pub_pose.publish(self._to_pose(msg, stamp))

    def _to_pose(self, acoustic: AcousticPosition, stamp) -> PoseWithCovarianceStamped:
        """Map acoustic x/y/z into a ROS pose.

        Water Linked reports z as depth (positive down). When pose_z_up is true,
        pose.z = -depth so the pose matches a typical z-up visualization frame.
        """
        pose = PoseWithCovarianceStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = self.frame_id
        pose.pose.pose.position.x = acoustic.x
        pose.pose.pose.position.y = acoustic.y
        pose.pose.pose.position.z = -acoustic.z if self.pose_z_up else acoustic.z
        pose.pose.pose.orientation.w = 1.0

        sigma = max(acoustic.std, self.min_std_m)
        if not acoustic.position_valid:
            # Inflate covariance heavily when fix is invalid.
            sigma = max(sigma, 1.0e3)
        var = sigma * sigma

        cov = [0.0] * 36
        cov[0] = var
        cov[7] = var
        cov[14] = var
        # Leave orientation covariance large / unused.
        cov[21] = 1.0e6
        cov[28] = 1.0e6
        cov[35] = 1.0e6
        pose.pose.covariance = cov
        return pose

    def _publish_global(
        self,
        data: dict,
        stamp,
        source: str,
        publisher,
        navsat_publisher,
    ) -> None:
        msg = GlobalPosition()
        msg.header.stamp = stamp
        msg.header.frame_id = 'wgs84'
        msg.latitude = float(data.get('lat', 0.0))
        msg.longitude = float(data.get('lon', 0.0))
        msg.orientation = float(data.get('orientation', -1.0))
        msg.cog = float(data.get('cog', -1.0))
        msg.sog = float(data.get('sog', -1.0))
        msg.hdop = float(data.get('hdop', -1.0))
        msg.numsats = float(data.get('numsats', -1.0))
        msg.fix_quality = float(data.get('fix_quality', 0.0))
        msg.source = source
        publisher.publish(msg)

        fix = NavSatFix()
        fix.header.stamp = stamp
        fix.header.frame_id = 'wgs84'
        fix.latitude = msg.latitude
        fix.longitude = msg.longitude
        fix.altitude = math.nan

        status = NavSatStatus()
        if msg.fix_quality > 0.0 and not (
            msg.latitude == 0.0 and msg.longitude == 0.0
        ):
            status.status = NavSatStatus.STATUS_FIX
        else:
            status.status = NavSatStatus.STATUS_NO_FIX
        status.service = NavSatStatus.SERVICE_GPS
        fix.status = status

        if msg.hdop > 0.0:
            # Approximate horizontal variance from HDOP (meters^2).
            h_var = (msg.hdop * 2.0) ** 2
        else:
            h_var = 100.0
        fix.position_covariance[0] = h_var
        fix.position_covariance[4] = h_var
        fix.position_covariance[8] = 1.0e6
        fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_APPROXIMATED
        navsat_publisher.publish(fix)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = UgpsNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
