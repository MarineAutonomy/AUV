from typing import List

import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32MultiArray

from interfaces.msg import Actuator


N_THRUSTERS = 8


class ActuatorBridge(Node):
    """
    Mirrors /auv/thruster_cmd (8 PWM, Arduino order) as interfaces/Actuator for the simulator.

    Index order (same as Arduino processMessage()):
      0 psfr, 1 sbfr, 2 psaf, 3 sbaf, 4 psms1, 5 sbms1, 6 psms2, 7 sbms2
    Published as th_01..th_08 in that order; the simulator vessel config must give
    those thrusters actuator_id 1..8 to match.

    PWM -> RPM is linear: pwm_neutral -> 0, pwm_neutral +/- pwm_range -> +/- n_max.
    """

    def __init__(self) -> None:
        super().__init__("actuator_bridge")

        self.declare_parameter("input_topic", "/auv/thruster_cmd")
        self.declare_parameter("output_topic", "/timi_01/actuator_cmd")
        self.declare_parameter("frame_id", "base_link")
        self.declare_parameter("pwm_neutral", 1500)
        self.declare_parameter("pwm_range", 400)
        self.declare_parameter("n_max", 2668.0)
        self.declare_parameter(
            "actuator_names", [f"th_{i:02d}" for i in range(1, N_THRUSTERS + 1)]
        )
        # +1 / -1 per thruster, for props mounted reversed in the sim vs the real vehicle.
        self.declare_parameter("directions", [1.0] * N_THRUSTERS)
        self.declare_parameter("publish_rate_hz", 20.0)
        # Same neutral-on-silence behaviour as arduino_ps, so the sim sees what the thrusters see.
        self.declare_parameter("command_timeout_sec", 0.5)

        self._names = [str(n) for n in self.get_parameter("actuator_names").value]
        self._directions = [float(d) for d in self.get_parameter("directions").value]
        if len(self._names) != N_THRUSTERS or len(self._directions) != N_THRUSTERS:
            raise ValueError(
                f"actuator_names and directions must each have {N_THRUSTERS} entries"
            )

        neutral = int(self.get_parameter("pwm_neutral").value)
        self._pwm = [neutral] * N_THRUSTERS
        self._last_cmd_time = None

        input_topic = str(self.get_parameter("input_topic").value)
        output_topic = str(self.get_parameter("output_topic").value)
        period = 1.0 / max(1e-3, float(self.get_parameter("publish_rate_hz").value))

        self._sub = self.create_subscription(Int32MultiArray, input_topic, self._on_cmd, 10)
        self._pub = self.create_publisher(Actuator, output_topic, 10)
        self._timer = self.create_timer(period, self._on_timer)

        self.get_logger().info(
            f"actuator_bridge started | {input_topic} (PWM) -> {output_topic} (RPM)"
        )

    def _on_cmd(self, msg: Int32MultiArray) -> None:
        if len(msg.data) != N_THRUSTERS:
            self.get_logger().warn(
                f"Expected {N_THRUSTERS} thruster values, got {len(msg.data)} — ignoring"
            )
            return
        self._pwm = [int(v) for v in msg.data]
        self._last_cmd_time = self.get_clock().now()

    def _on_timer(self) -> None:
        neutral = int(self.get_parameter("pwm_neutral").value)
        timeout = float(self.get_parameter("command_timeout_sec").value)
        stale = (
            self._last_cmd_time is None
            or (self.get_clock().now() - self._last_cmd_time).nanoseconds * 1e-9 > timeout
        )
        pwm = [neutral] * N_THRUSTERS if stale else self._pwm
        self._publish(self._to_rpm(pwm))

    def _to_rpm(self, pwm: List[int]) -> List[float]:
        neutral = float(self.get_parameter("pwm_neutral").value)
        span = max(1.0, float(self.get_parameter("pwm_range").value))
        n_max = float(self.get_parameter("n_max").value)
        rpm = []
        for value, direction in zip(pwm, self._directions):
            u = max(-1.0, min(1.0, (float(value) - neutral) / span))
            rpm.append(direction * u * n_max)
        return rpm

    def _publish(self, rpm: List[float]) -> None:
        msg = Actuator()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = str(self.get_parameter("frame_id").value)
        msg.actuator_values = rpm
        msg.actuator_names = self._names
        self._pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ActuatorBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
