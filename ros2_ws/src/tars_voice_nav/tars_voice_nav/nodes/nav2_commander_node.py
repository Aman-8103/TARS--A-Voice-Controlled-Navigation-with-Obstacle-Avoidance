"""ROS 2 Nav2 action client node triggered by voice waypoint commands."""

import os
from typing import Optional

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from tars_voice_nav.core.intent_parser import IntentType, VoiceCommand
from tars_voice_nav.core.nav_waypoints import WaypointRegistry, yaw_to_quaternion


class Nav2CommanderNode(Node):
    """
    Listens to /tars/voice_command for autonomous waypoint requests and
    dispatches NavigateToPose goals to the Nav2 stack.
    """

    def __init__(self) -> None:
        super().__init__('nav2_commander_node')

        self.declare_parameter('waypoints_file', '')
        self.declare_parameter('goal_timeout_sec', 120.0)
        self.declare_parameter('default_frame_id', 'map')

        waypoints_file = str(self.get_parameter('waypoints_file').value)
        if not waypoints_file:
            pkg_share = get_package_share_directory('tars_voice_nav')
            waypoints_file = os.path.join(pkg_share, 'config', 'waypoints.yaml')

        self.default_frame_id = str(self.get_parameter('default_frame_id').value)
        self.registry = WaypointRegistry.from_yaml(waypoints_file)

        self._nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self._goal_handle = None
        self._active_waypoint: Optional[str] = None

        self.cmd_sub = self.create_subscription(
            String, '/tars/voice_command', self._on_voice_command, 10
        )
        self.nav_status_pub = self.create_publisher(String, '/tars/nav_status', 10)
        self.ward_markers_pub = self.create_publisher(
            MarkerArray, '/tars/ward_markers', 10
        )
        self.create_timer(1.0, self._publish_ward_markers)

        self.get_logger().info(
            f'Nav2CommanderNode ready. Loaded waypoints: {self.registry.names()}'
        )

    def _publish_ward_markers(self) -> None:
        """Publish RViz2 floating ward name labels and goal pins on /tars/ward_markers."""
        ward_numbers = {
            'office': '1. OFFICE',
            'kitchen': '2. KITCHEN',
            'house': '3. HOUSE',
            'school': '4. SCHOOL',
            'office_2': '5. OFFICE-2',
            'hospital': '6. HOSPITAL',
            'market': '7. MARKET',
            'shop': '8. SHOP',
            'playground': '9. PLAYGROUND',
            'home': 'HOME',
        }
        markers = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        for idx, name in enumerate(self.registry.names()):
            wp = self.registry.get(name)
            if wp is None:
                continue
            is_target = (self._active_waypoint == name and self._goal_handle is not None)
            r, g, b = (0.15, 0.95, 0.35) if is_target else (0.10, 0.80, 0.95)

            pin = Marker()
            pin.header.frame_id = self.default_frame_id
            pin.header.stamp = stamp
            pin.ns = 'ward_pins'
            pin.id = idx * 2
            pin.type = Marker.CYLINDER
            pin.action = Marker.ADD
            pin.pose.position.x = wp.x
            pin.pose.position.y = wp.y
            pin.pose.position.z = 0.05
            pin.scale.x = 0.35
            pin.scale.y = 0.35
            pin.scale.z = 0.06
            pin.color.r = r
            pin.color.g = g
            pin.color.b = b
            pin.color.a = 0.80
            markers.markers.append(pin)

            lbl = Marker()
            lbl.header.frame_id = self.default_frame_id
            lbl.header.stamp = stamp
            lbl.ns = 'ward_labels'
            lbl.id = idx * 2 + 1
            lbl.type = Marker.TEXT_VIEW_FACING
            lbl.action = Marker.ADD
            lbl.pose.position.x = wp.x
            lbl.pose.position.y = wp.y
            lbl.pose.position.z = 0.55
            lbl.scale.z = 0.42
            lbl.color.r = 1.0 if not is_target else 0.25
            lbl.color.g = 1.0
            lbl.color.b = 1.0 if not is_target else 0.35
            lbl.color.a = 1.0
            lbl.text = ward_numbers.get(name, name.upper())
            markers.markers.append(lbl)

        self.ward_markers_pub.publish(markers)

    def _publish_status(self, text: str) -> None:
        msg = String()
        msg.data = text
        self.nav_status_pub.publish(msg)

    def _on_voice_command(self, msg: String) -> None:
        try:
            cmd = VoiceCommand.from_json(msg.data)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'Invalid voice_command JSON: {exc}')
            return

        if cmd.intent == IntentType.NAV_WAYPOINT and cmd.waypoint:
            self._send_waypoint_goal(cmd.waypoint)
        elif cmd.intent in (
            IntentType.CANCEL_NAV,
            IntentType.STOP,
            IntentType.EMERGENCY_STOP,
            IntentType.MOVE,
        ):
            self._cancel_active_goal(reason=f'Interrupted by {cmd.intent.value}')

    def _send_waypoint_goal(self, waypoint_name: str) -> None:
        wp = self.registry.get(waypoint_name)
        if wp is None:
            warn_msg = f'Unknown waypoint "{waypoint_name}". Available: {self.registry.names()}'
            self.get_logger().warn(warn_msg)
            self._publish_status(warn_msg)
            return

        if not self._nav_client.server_is_ready():
            err_msg = (
                'Nav2 action server (/navigate_to_pose) still starting up. '
                'Wait a few seconds for lifecycle_manager_navigation to activate.'
            )
            self.get_logger().warn(err_msg)
            self._publish_status(err_msg)
            return

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = PoseStamped()
        goal_msg.pose.header.frame_id = self.default_frame_id
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = wp.x
        goal_msg.pose.pose.position.y = wp.y
        goal_msg.pose.pose.position.z = 0.0

        qx, qy, qz, qw = yaw_to_quaternion(wp.yaw)
        goal_msg.pose.pose.orientation.x = qx
        goal_msg.pose.pose.orientation.y = qy
        goal_msg.pose.pose.orientation.z = qz
        goal_msg.pose.pose.orientation.w = qw

        self._active_waypoint = wp.name
        self._publish_status(
            f'NAVIGATING to {wp.name} ({wp.x:.2f}, {wp.y:.2f})'
        )
        self.get_logger().info(
            f'Dispatching Nav2 goal -> {wp.name} ({wp.x:.2f}, {wp.y:.2f}, yaw={wp.yaw:.2f})'
        )

        send_future = self._nav_client.send_goal_async(
            goal_msg, feedback_callback=self._on_feedback
        )
        send_future.add_done_callback(self._on_goal_response)

    def _on_goal_response(self, future) -> None:
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn('Nav2 goal rejected.')
            self._publish_status(f'REJECTED: {self._active_waypoint}')
            self._goal_handle = None
            return

        self._goal_handle = goal_handle
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._on_result)

    def _on_feedback(self, feedback_msg) -> None:
        dist = feedback_msg.feedback.distance_remaining
        self._publish_status(
            f'IN_PROGRESS ({self._active_waypoint}): {dist:.2f}m remaining'
        )

    def _on_result(self, future) -> None:
        status_code = future.result().status
        wp = self._active_waypoint or 'goal'
        if status_code == 4:  # SUCCEEDED
            self.get_logger().info(f'Reached waypoint "{wp}".')
            self._publish_status(f'SUCCEEDED: arrived at {wp}')
        elif status_code == 5:  # CANCELED
            self.get_logger().info(f'Navigation to "{wp}" canceled.')
            self._publish_status(f'CANCELED: {wp}')
        else:
            self.get_logger().warn(f'Navigation to "{wp}" ended (status={status_code}).')
            self._publish_status(f'FAILED (code={status_code}): {wp}')
        self._goal_handle = None

    def _cancel_active_goal(self, reason: str) -> None:
        if self._goal_handle is not None:
            self.get_logger().info(f'Canceling active Nav2 goal: {reason}')
            self._goal_handle.cancel_goal_async()
            self._goal_handle = None
            self._publish_status(f'CANCELED: {reason}')


def main(args=None) -> None:
    rclpy.init(args=args)
    node = Nav2CommanderNode()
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
