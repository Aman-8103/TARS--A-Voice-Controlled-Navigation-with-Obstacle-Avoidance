"""Telemetry monitor node summarizing pose, velocity, LiDAR clearance, and Nav2 state."""

import json
import math

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import String


class TelemetryMonitorNode(Node):
    """Logs periodic TARS system telemetry for demonstration and evaluation."""

    def __init__(self) -> None:
        super().__init__('telemetry_monitor_node')
        self.declare_parameter('report_rate_hz', 2.0)

        self._pose = (0.0, 0.0, 0.0)
        self._vel = (0.0, 0.0)
        self._safety_summary = 'NO_SCAN_YET'
        self._nav_summary = 'IDLE'
        self._last_voice = '-'

        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.create_subscription(String, '/tars/safety_status', self._on_safety, 10)
        self.create_subscription(String, '/tars/nav_status', self._on_nav, 10)
        self.create_subscription(String, '/tars/voice_transcript', self._on_voice, 10)

        rate = max(0.2, float(self.get_parameter('report_rate_hz').value))
        self.create_timer(1.0 / rate, self._report)

    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        self._pose = (p.x, p.y, yaw)
        self._vel = (msg.twist.twist.linear.x, msg.twist.twist.angular.z)

    def _on_safety(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            self._safety_summary = (
                f"{data.get('state')} front={data.get('front_m')}m "
                f"override={data.get('override_active')}"
            )
        except Exception:  # noqa: BLE001
            self._safety_summary = msg.data

    def _on_nav(self, msg: String) -> None:
        self._nav_summary = msg.data

    def _on_voice(self, msg: String) -> None:
        self._last_voice = msg.data

    def _report(self) -> None:
        x, y, yaw = self._pose
        vx, wz = self._vel
        self.get_logger().info(
            f'Pose=({x:.2f}, {y:.2f}, {math.degrees(yaw):.1f}deg) '
            f'Vel=({vx:.2f}, {wz:.2f}) | Safety=[{self._safety_summary}] | '
            f'Voice="{self._last_voice}" | Nav=[{self._nav_summary}]'
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TelemetryMonitorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
