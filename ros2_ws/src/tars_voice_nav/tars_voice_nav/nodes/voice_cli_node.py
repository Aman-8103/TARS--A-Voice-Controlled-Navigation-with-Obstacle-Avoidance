"""Interactive CLI & automated demo runner for sending simulated voice commands."""

import argparse
import json
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


DEMO_SEQUENCE = [
    ('go forward', 4.0),
    ('turn left', 2.0),
    ('go forward', 3.5),
    ('stop', 1.5),
    ('navigate to kitchen', 2.0),
    ('cancel navigation', 1.5),
]


class VoiceCliNode(Node):
    """Publishes typed or scripted commands to /tars/voice_text_input."""

    def __init__(self) -> None:
        super().__init__('voice_cli_node')
        self.pub = self.create_publisher(String, '/tars/voice_text_input', 10)
        self.safety_sub = self.create_subscription(
            String, '/tars/safety_status', self._on_safety, 10
        )
        self.nav_sub = self.create_subscription(
            String, '/tars/nav_status', self._on_nav, 10
        )
        self._last_safety_state = ''

    def send_phrase(self, phrase: str) -> None:
        msg = String()
        msg.data = phrase
        self.pub.publish(msg)
        self.get_logger().info(f'Sent voice text: "{phrase}"')

    def _on_safety(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            state = data.get('state', '')
            override = data.get('override_active', False)
            reason = data.get('reason', '')
        except Exception:  # noqa: BLE001
            return

        if override and state != self._last_safety_state:
            self._last_safety_state = state
            print(f'\n[SAFETY SHIELD] {state}: {reason}\nTARS Voice > ', end='', flush=True)
        elif not override and self._last_safety_state:
            self._last_safety_state = ''
            print('\n[SAFETY SHIELD] CLEAR: Path clear\nTARS Voice > ', end='', flush=True)

    def _on_nav(self, msg: String) -> None:
        print(f'\n[NAV2] {msg.data}')


def main(args=None) -> None:
    parser = argparse.ArgumentParser(description='TARS Voice CLI Simulator')
    parser.add_argument(
        '--demo',
        action='store_true',
        help='Run scripted demo sequence automatically',
    )
    parsed, ros_args = parser.parse_known_args(sys.argv[1:])

    rclpy.init(args=ros_args)
    node = VoiceCliNode()

    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    try:
        if parsed.demo:
            print('=== Running TARS Scripted Voice Demo ===')
            for phrase, wait_sec in DEMO_SEQUENCE:
                print(f'>> Saying: "{phrase}" (waiting {wait_sec}s)')
                node.send_phrase(phrase)
                time.sleep(wait_sec)
            print('=== Demo sequence finished ===')
        else:
            print('=== TARS Voice Command CLI ===')
            print(
                'Examples: "go forward", "turn left", "turn right", "backward", '
                '"faster", "stop", "go to kitchen", "go home", "quit"'
            )
            while rclpy.ok():
                line = input('TARS Voice > ').strip()
                if not line:
                    continue
                if line.lower() in ('quit', 'exit', 'q'):
                    break
                node.send_phrase(line)
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
