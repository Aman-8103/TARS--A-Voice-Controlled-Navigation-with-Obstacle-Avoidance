"""ROS 2 node implementing reactive LiDAR obstacle avoidance and RViz markers."""

import json
import math
import os
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Point, Twist, TwistStamped
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from tars_voice_nav.core.intent_parser import IntentType, VoiceCommand
from tars_voice_nav.core.obstacle_avoidance import (
    AvoidanceConfig,
    AvoidanceOutput,
    LidarObstacleAvoidance,
    SafetyState,
    SectorDistances,
)


class ObstacleAvoidanceNode(Node):
    """
    Subscribes to /scan and /tars/cmd_vel_raw, enforces LiDAR safety zones,
    publishes collision-safe /cmd_vel commands during voice teleoperation,
    and emits RViz2 MarkerArray safety visualizations.
    """

    def __init__(self) -> None:
        super().__init__('obstacle_avoidance_node')

        self.declare_parameter('control_rate_hz', 15.0)
        self.declare_parameter('stop_distance', 0.35)
        self.declare_parameter('caution_distance', 0.70)
        self.declare_parameter('clear_distance', 0.90)
        self.declare_parameter('rear_stop_distance', 0.30)
        self.declare_parameter('max_linear_vel', 0.22)
        self.declare_parameter('max_angular_vel', 1.20)
        self.declare_parameter('avoidance_angular_vel', 0.75)
        self.declare_parameter('avoidance_creep_vel', 0.05)
        self.declare_parameter('front_half_angle_deg', 35.0)
        self.declare_parameter('side_max_angle_deg', 105.0)
        self.declare_parameter('cmd_timeout_sec', 1.0)
        self.declare_parameter('safety_enabled', True)
        self.declare_parameter('marker_frame_id', 'base_link')
        default_stamped = os.environ.get('ROS_DISTRO', '').lower() == 'jazzy'
        self.declare_parameter('use_stamped_cmd_vel', default_stamped)

        cfg = AvoidanceConfig(
            stop_distance=float(self.get_parameter('stop_distance').value),
            caution_distance=float(self.get_parameter('caution_distance').value),
            clear_distance=float(self.get_parameter('clear_distance').value),
            rear_stop_distance=float(self.get_parameter('rear_stop_distance').value),
            max_linear_vel=float(self.get_parameter('max_linear_vel').value),
            max_angular_vel=float(self.get_parameter('max_angular_vel').value),
            avoidance_angular_vel=float(
                self.get_parameter('avoidance_angular_vel').value
            ),
            avoidance_creep_vel=float(
                self.get_parameter('avoidance_creep_vel').value
            ),
            front_half_angle_deg=float(
                self.get_parameter('front_half_angle_deg').value
            ),
            side_max_angle_deg=float(self.get_parameter('side_max_angle_deg').value),
            safety_enabled=bool(self.get_parameter('safety_enabled').value),
        )
        self.avoidance = LidarObstacleAvoidance(cfg)
        self.cmd_timeout_sec = float(self.get_parameter('cmd_timeout_sec').value)
        self.marker_frame_id = str(self.get_parameter('marker_frame_id').value)
        self.use_stamped_cmd_vel = bool(
            self.get_parameter('use_stamped_cmd_vel').value
        )

        # Subscribers
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self._on_scan, qos_profile_sensor_data
        )
        self.raw_cmd_sub = self.create_subscription(
            Twist, '/tars/cmd_vel_raw', self._on_raw_cmd, 10
        )
        self.voice_cmd_sub = self.create_subscription(
            String, '/tars/voice_command', self._on_voice_command, 10
        )

        # Publishers (Jazzy TurtleBot3 uses TwistStamped; Humble uses Twist)
        if self.use_stamped_cmd_vel:
            self.cmd_vel_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        else:
            self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.safety_status_pub = self.create_publisher(String, '/tars/safety_status', 10)
        self.marker_pub = self.create_publisher(
            MarkerArray, '/tars/safety_markers', 10
        )

        self._latest_sectors: Optional[SectorDistances] = None
        self._last_raw_cmd = Twist()
        self._last_raw_cmd_time: Optional[float] = None
        self._emergency_latched = False
        self._last_logged_state: Optional[SafetyState] = None

        rate_hz = max(1.0, float(self.get_parameter('control_rate_hz').value))
        self.create_timer(1.0 / rate_hz, self._control_loop)

        self.get_logger().info(
            f'TARS ObstacleAvoidanceNode active (stop={cfg.stop_distance}m, '
            f'caution={cfg.caution_distance}m, stamped={self.use_stamped_cmd_vel}).'
        )

    def _publish_cmd_vel(self, linear_x: float, angular_z: float) -> None:
        """Publish Twist or TwistStamped depending on ROS 2 distro setting."""
        if self.use_stamped_cmd_vel:
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self.marker_frame_id
            msg.twist.linear.x = float(linear_x)
            msg.twist.angular.z = float(angular_z)
            self.cmd_vel_pub.publish(msg)
        else:
            msg = Twist()
            msg.linear.x = float(linear_x)
            msg.angular.z = float(angular_z)
            self.cmd_vel_pub.publish(msg)

    def _on_scan(self, msg: LaserScan) -> None:
        self._latest_sectors = self.avoidance.analyze_scan(
            ranges=msg.ranges,
            angle_min=msg.angle_min,
            angle_increment=msg.angle_increment,
            range_min=msg.range_min,
            range_max=msg.range_max,
        )

    def _on_raw_cmd(self, msg: Twist) -> None:
        self._last_raw_cmd = msg
        self._last_raw_cmd_time = self.get_clock().now().nanoseconds * 1e-9

    def _on_voice_command(self, msg: String) -> None:
        try:
            cmd = VoiceCommand.from_json(msg.data)
        except Exception:  # noqa: BLE001
            return

        if cmd.intent == IntentType.EMERGENCY_STOP:
            self._emergency_latched = True
            self._publish_cmd_vel(0.0, 0.0)
            self.get_logger().warn('EMERGENCY STOP latched by voice command.')
        elif cmd.intent in (IntentType.MOVE, IntentType.NAV_WAYPOINT):
            self._emergency_latched = False

    def _control_loop(self) -> None:
        now_sec = self.get_clock().now().nanoseconds * 1e-9
        sectors = self._latest_sectors

        if sectors is None:
            # Fail-safe: do not move forward blindly before first LiDAR scan arrives
            return

        teleop_fresh = (
            self._last_raw_cmd_time is not None
            and (now_sec - self._last_raw_cmd_time) <= self.cmd_timeout_sec
        )

        if self._emergency_latched:
            self._publish_cmd_vel(0.0, 0.0)
            out = AvoidanceOutput(
                linear_x=0.0,
                angular_z=0.0,
                state=SafetyState.EMERGENCY_STOP,
                sectors=sectors,
                override_active=True,
                reason='Emergency stop latched',
            )
        elif teleop_fresh:
            out = self.avoidance.compute_safe_velocity(
                self._last_raw_cmd.linear.x,
                self._last_raw_cmd.angular.z,
                sectors,
            )
            self._publish_cmd_vel(out.linear_x, out.angular_z)
        else:
            # Teleop inactive (e.g. Nav2 autonomous mode); monitor safety without stealing /cmd_vel
            out = self.avoidance.compute_safe_velocity(0.0, 0.0, sectors)

        if out.state != self._last_logged_state:
            self.get_logger().info(
                f'Safety state -> {out.state.value} ({out.reason})'
            )
            self._last_logged_state = out.state

        self._publish_safety_status(out, teleop_fresh)
        self._publish_markers(out)

    def _publish_safety_status(self, out: AvoidanceOutput, teleop_active: bool) -> None:
        payload = {
            'state': out.state.value,
            'override_active': out.override_active,
            'teleop_active': teleop_active,
            'cmd_linear_x': round(out.linear_x, 3),
            'cmd_angular_z': round(out.angular_z, 3),
            'front_m': round(out.sectors.front, 3),
            'front_left_m': round(out.sectors.front_left, 3),
            'front_right_m': round(out.sectors.front_right, 3),
            'left_m': round(out.sectors.left, 3),
            'right_m': round(out.sectors.right, 3),
            'rear_m': round(out.sectors.rear, 3),
            'min_overall_m': round(out.sectors.min_overall, 3),
            'reason': out.reason,
        }
        msg = String()
        msg.data = json.dumps(payload)
        self.safety_status_pub.publish(msg)

    def _publish_markers(self, out: AvoidanceOutput) -> None:
        """Publish RViz2 markers: safety ring + front clearance beam."""
        markers = MarkerArray()
        stamp = self.get_clock().now().to_msg()

        color_map = {
            SafetyState.CLEAR: (0.15, 0.85, 0.30, 0.85),
            SafetyState.CAUTION: (0.95, 0.75, 0.10, 0.90),
            SafetyState.AVOIDING: (1.00, 0.45, 0.05, 0.95),
            SafetyState.EMERGENCY_STOP: (0.95, 0.10, 0.10, 0.95),
        }
        r, g, b, a = color_map[out.state]

        # Ring representing stop_distance perimeter around robot
        ring = Marker()
        ring.header.frame_id = self.marker_frame_id
        ring.header.stamp = stamp
        ring.ns = 'tars_safety_ring'
        ring.id = 0
        ring.type = Marker.LINE_STRIP
        ring.action = Marker.ADD
        ring.scale.x = 0.03
        ring.color.r = r
        ring.color.g = g
        ring.color.b = b
        ring.color.a = a

        radius = self.avoidance.config.stop_distance
        for step in range(37):
            theta = (2.0 * math.pi * step) / 36.0
            pt = Point()
            pt.x = radius * math.cos(theta)
            pt.y = radius * math.sin(theta)
            pt.z = 0.05
            ring.points.append(pt)
        markers.markers.append(ring)

        # Text status badge floating above robot
        badge = Marker()
        badge.header.frame_id = self.marker_frame_id
        badge.header.stamp = stamp
        badge.ns = 'tars_safety_text'
        badge.id = 1
        badge.type = Marker.TEXT_VIEW_FACING
        badge.action = Marker.ADD
        badge.pose.position.z = 0.45
        badge.scale.z = 0.12
        badge.color.r = r
        badge.color.g = g
        badge.color.b = b
        badge.color.a = 1.0
        badge.text = f'{out.state.value} ({out.sectors.front:.2f}m)'
        markers.markers.append(badge)

        self.marker_pub.publish(markers)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ObstacleAvoidanceNode()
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
