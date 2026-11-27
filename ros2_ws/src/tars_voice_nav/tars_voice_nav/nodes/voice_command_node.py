"""ROS 2 node for offline Vosk speech recognition and voice command publishing."""

import json
import os
import queue
import threading
from typing import Optional

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String

from tars_voice_nav.core.intent_parser import (
    IntentType,
    VoiceCommand,
    VoiceIntentParser,
)


class VoiceCommandNode(Node):
    """
    Captures speech via Vosk (or accepts text via /tars/voice_text_input),
    parses intents using VoiceIntentParser, and publishes structured commands
    and raw teleoperation Twist velocities.
    """

    def __init__(self) -> None:
        super().__init__('voice_command_node')

        self.declare_parameter('use_microphone', True)
        self.declare_parameter('vosk_model_path', '')
        self.declare_parameter('sample_rate', 16000)
        self.declare_parameter('audio_block_size', 4000)
        self.declare_parameter('wake_word', '')
        self.declare_parameter('use_constrained_grammar', True)
        self.declare_parameter('default_linear_speed', 0.18)
        self.declare_parameter('default_angular_speed', 0.65)
        self.declare_parameter('min_linear_speed', 0.08)
        self.declare_parameter('max_linear_speed', 0.24)
        self.declare_parameter('turn_duration_sec', 1.5)

        self.use_microphone = bool(self.get_parameter('use_microphone').value)
        self.vosk_model_path = str(self.get_parameter('vosk_model_path').value)
        self.sample_rate = int(self.get_parameter('sample_rate').value)
        self.audio_block_size = int(self.get_parameter('audio_block_size').value)
        wake_word = str(self.get_parameter('wake_word').value)
        self.use_grammar = bool(self.get_parameter('use_constrained_grammar').value)
        self.turn_duration_sec = float(self.get_parameter('turn_duration_sec').value)

        self.parser = VoiceIntentParser(
            linear_speed=float(self.get_parameter('default_linear_speed').value),
            angular_speed=float(self.get_parameter('default_angular_speed').value),
            min_linear_speed=float(self.get_parameter('min_linear_speed').value),
            max_linear_speed=float(self.get_parameter('max_linear_speed').value),
            wake_word=wake_word,
        )

        # Publishers
        self.transcript_pub = self.create_publisher(String, '/tars/voice_transcript', 10)
        self.command_pub = self.create_publisher(String, '/tars/voice_command', 10)
        self.raw_vel_pub = self.create_publisher(Twist, '/tars/cmd_vel_raw', 10)
        self.status_pub = self.create_publisher(String, '/tars/status', 10)

        # Text fallback / CLI input subscriber
        self.text_sub = self.create_subscription(
            String, '/tars/voice_text_input', self._on_text_input, 10
        )

        # Active teleoperation state
        self._teleop_active = False
        self._active_linear_x = 0.0
        self._active_angular_z = 0.0
        self._teleop_expire_time: Optional[float] = None
        self._stop_burst_remaining = 0

        # 10 Hz velocity refresh timer for teleop mode
        self.create_timer(0.1, self._publish_teleop_tick)

        self._stop_event = threading.Event()
        self._audio_queue: queue.Queue = queue.Queue()
        self._mic_thread: Optional[threading.Thread] = None

        if self.use_microphone:
            self._start_vosk_thread()
        else:
            self.get_logger().info(
                'Microphone disabled (use_microphone=false). '
                'Send commands via /tars/voice_text_input or `ros2 run tars_voice_nav voice_cli`.'
            )

        self.get_logger().info('TARS VoiceCommandNode initialized.')

    def _resolve_vosk_model(self) -> Optional[str]:
        """Search configured path and common user directories for a Vosk model."""
        candidates = []
        if self.vosk_model_path:
            candidates.append(os.path.expanduser(self.vosk_model_path))
        candidates.extend([
            os.path.expanduser('~/vosk_models/vosk-model-small-en-us-0.15'),
            os.path.expanduser('~/vosk-model-small-en-us-0.15'),
            '/opt/vosk/vosk-model-small-en-us-0.15',
        ])
        for path in candidates:
            if path and os.path.isdir(path):
                return path
        return None

    def _start_vosk_thread(self) -> None:
        model_path = self._resolve_vosk_model()
        if not model_path:
            self.get_logger().warn(
                'Vosk model directory not found! Falling back to /tars/voice_text_input. '
                'Run scripts/setup_vosk.sh or pass vosk_model_path:=/path/to/model.'
            )
            return

        try:
            import vosk  # type: ignore
            import sounddevice as sd  # type: ignore
        except ImportError as exc:
            self.get_logger().warn(
                f'Vosk/sounddevice not available ({exc}). Falling back to text input topic.'
            )
            return

        vosk.SetLogLevel(-1)
        model = vosk.Model(model_path)
        if self.use_grammar:
            recognizer = vosk.KaldiRecognizer(
                model, self.sample_rate, self.parser.get_vosk_grammar()
            )
        else:
            recognizer = vosk.KaldiRecognizer(model, self.sample_rate)

        def audio_callback(indata, frames, time_info, status):
            del frames, time_info
            if status:
                self.get_logger().debug(f'Audio status: {status}')
            self._audio_queue.put(bytes(indata))

        def worker():
            try:
                with sd.RawInputStream(
                    samplerate=self.sample_rate,
                    blocksize=self.audio_block_size,
                    dtype='int16',
                    channels=1,
                    callback=audio_callback,
                ):
                    self.get_logger().info(
                        f'Vosk listening on microphone ({model_path})...'
                    )
                    while not self._stop_event.is_set() and rclpy.ok():
                        try:
                            data = self._audio_queue.get(timeout=0.5)
                        except queue.Empty:
                            continue
                        if recognizer.AcceptWaveform(data):
                            result = json.loads(recognizer.Result())
                            text = result.get('text', '').strip()
                            if text and text != '[unk]':
                                self._handle_transcript(text, source='vosk_mic')
            except Exception as exc:  # noqa: BLE001
                self.get_logger().error(
                    f'Microphone stream error ({exc}). Use voice_cli or check audio device.'
                )

        self._mic_thread = threading.Thread(target=worker, daemon=True)
        self._mic_thread.start()

    def _on_text_input(self, msg: String) -> None:
        text = msg.data.strip()
        if text:
            self._handle_transcript(text, source='text_topic')

    def _handle_transcript(self, text: str, source: str) -> None:
        """Parse recognized text, publish command metadata, and update teleop state."""
        transcript_msg = String()
        transcript_msg.data = text
        self.transcript_pub.publish(transcript_msg)

        cmd: VoiceCommand = self.parser.parse(text)
        cmd_msg = String()
        cmd_msg.data = cmd.to_json()
        self.command_pub.publish(cmd_msg)

        self.get_logger().info(
            f'[{source}] "{text}" -> intent={cmd.intent.value} ({cmd.reason})'
        )

        now_sec = self.get_clock().now().nanoseconds * 1e-9

        if cmd.intent == IntentType.MOVE:
            self._teleop_active = True
            self._active_linear_x = cmd.linear_x
            self._active_angular_z = cmd.angular_z
            # Finite duration for pure in-place turns when configured
            if abs(cmd.linear_x) < 1e-4 and abs(cmd.angular_z) > 1e-4 and self.turn_duration_sec > 0.0:
                self._teleop_expire_time = now_sec + self.turn_duration_sec
            else:
                self._teleop_expire_time = None

        elif cmd.intent in (IntentType.SPEED_UP, IntentType.SLOW_DOWN):
            if self._teleop_active and abs(self._active_linear_x) > 1e-4:
                sign = 1.0 if self._active_linear_x > 0.0 else -0.75
                self._active_linear_x = sign * self.parser.linear_speed

        elif cmd.intent in (IntentType.STOP, IntentType.EMERGENCY_STOP):
            self._teleop_active = False
            self._active_linear_x = 0.0
            self._active_angular_z = 0.0
            self._teleop_expire_time = None
            self._stop_burst_remaining = 5

        elif cmd.intent in (IntentType.NAV_WAYPOINT, IntentType.CANCEL_NAV):
            # Yield /cmd_vel control to Nav2
            self._teleop_active = False
            self._active_linear_x = 0.0
            self._active_angular_z = 0.0
            self._teleop_expire_time = None

        status_msg = String()
        status_msg.data = f'{cmd.intent.value}: {cmd.reason}'
        self.status_pub.publish(status_msg)

    def _publish_teleop_tick(self) -> None:
        now_sec = self.get_clock().now().nanoseconds * 1e-9

        if self._teleop_expire_time is not None and now_sec >= self._teleop_expire_time:
            self._teleop_active = False
            self._active_linear_x = 0.0
            self._active_angular_z = 0.0
            self._teleop_expire_time = None
            self._stop_burst_remaining = 3

        if self._teleop_active:
            twist = Twist()
            twist.linear.x = self._active_linear_x
            twist.angular.z = self._active_angular_z
            self.raw_vel_pub.publish(twist)
        elif self._stop_burst_remaining > 0:
            self.raw_vel_pub.publish(Twist())
            self._stop_burst_remaining -= 1

    def destroy_node(self) -> None:
        self._stop_event.set()
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = VoiceCommandNode()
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
