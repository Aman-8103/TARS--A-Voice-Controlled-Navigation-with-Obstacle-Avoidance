"""Voice command intent parser for TARS navigation and teleoperation."""

from dataclasses import dataclass
from enum import Enum
import json
import re
from typing import Dict, List, Optional


class IntentType(str, Enum):
    """High-level robot command intents extracted from speech."""

    MOVE = 'MOVE'
    STOP = 'STOP'
    EMERGENCY_STOP = 'EMERGENCY_STOP'
    SPEED_UP = 'SPEED_UP'
    SLOW_DOWN = 'SLOW_DOWN'
    NAV_WAYPOINT = 'NAV_WAYPOINT'
    CANCEL_NAV = 'CANCEL_NAV'
    UNKNOWN = 'UNKNOWN'


@dataclass
class VoiceCommand:
    """Structured command parsed from raw recognized speech."""

    raw_text: str
    normalized_text: str
    intent: IntentType
    linear_x: float = 0.0
    angular_z: float = 0.0
    waypoint: Optional[str] = None
    confidence: float = 1.0
    reason: str = ''

    def to_json(self) -> str:
        """Serialize command to JSON string for ROS 2 topic transport."""
        return json.dumps({
            'raw_text': self.raw_text,
            'normalized_text': self.normalized_text,
            'intent': self.intent.value,
            'linear_x': round(self.linear_x, 4),
            'angular_z': round(self.angular_z, 4),
            'waypoint': self.waypoint,
            'confidence': round(self.confidence, 3),
            'reason': self.reason,
        })

    @classmethod
    def from_json(cls, payload: str) -> 'VoiceCommand':
        """Deserialize a VoiceCommand from a JSON string."""
        data = json.loads(payload)
        return cls(
            raw_text=data.get('raw_text', ''),
            normalized_text=data.get('normalized_text', ''),
            intent=IntentType(data.get('intent', IntentType.UNKNOWN.value)),
            linear_x=float(data.get('linear_x', 0.0)),
            angular_z=float(data.get('angular_z', 0.0)),
            waypoint=data.get('waypoint'),
            confidence=float(data.get('confidence', 1.0)),
            reason=data.get('reason', ''),
        )


DEFAULT_WAYPOINT_ALIASES: Dict[str, str] = {
    'home': 'home',
    'base': 'home',
    'start': 'home',
    'origin': 'home',
    'corridor': 'home',
    # 9-Ward Floorplan (1-Office .. 9-Playground)
    'office': 'office',
    'office 1': 'office',
    'office one': 'office',
    'ward 1': 'office',
    'ward one': 'office',
    'room 1': 'office',
    'room one': 'office',
    'kitchen': 'kitchen',
    'ward 2': 'kitchen',
    'ward two': 'kitchen',
    'room 2': 'kitchen',
    'room two': 'kitchen',
    'house': 'house',
    'ward 3': 'house',
    'ward three': 'house',
    'room 3': 'house',
    'room three': 'house',
    'school': 'school',
    'ward 4': 'school',
    'ward four': 'school',
    'room 4': 'school',
    'room four': 'school',
    'office 2': 'office_2',
    'office two': 'office_2',
    'office second': 'office_2',
    'second office': 'office_2',
    'ward 5': 'office_2',
    'ward five': 'office_2',
    'room 5': 'office_2',
    'room five': 'office_2',
    'hospital': 'hospital',
    'ward 6': 'hospital',
    'ward six': 'hospital',
    'room 6': 'hospital',
    'room six': 'hospital',
    'market': 'market',
    'ward 7': 'market',
    'ward seven': 'market',
    'room 7': 'market',
    'room seven': 'market',
    'shop': 'shop',
    'ward 8': 'shop',
    'ward eight': 'shop',
    'room 8': 'shop',
    'room eight': 'shop',
    'playground': 'playground',
    'play ground': 'playground',
    'ward 9': 'playground',
    'ward nine': 'playground',
    'room 9': 'playground',
    'room nine': 'playground',
    # Legacy aliases
    'warehouse': 'warehouse',
    'storage': 'warehouse',
    'dock': 'charging_dock',
    'charger': 'charging_dock',
    'charging': 'charging_dock',
    'charging dock': 'charging_dock',
    'charging station': 'charging_dock',
}


class VoiceIntentParser:
    """
    Rule-based + phrase-normalized voice command parser.

    Converts offline Vosk transcripts (or CLI text input) into deterministic
    velocity commands, speed adjustments, or Nav2 waypoint goals.
    """

    def __init__(
        self,
        linear_speed: float = 0.18,
        angular_speed: float = 0.65,
        min_linear_speed: float = 0.08,
        max_linear_speed: float = 0.24,
        wake_word: str = '',
        waypoint_aliases: Optional[Dict[str, str]] = None,
    ) -> None:
        self.linear_speed = float(linear_speed)
        self.angular_speed = float(angular_speed)
        self.min_linear_speed = float(min_linear_speed)
        self.max_linear_speed = float(max_linear_speed)
        self.wake_word = wake_word.strip().lower()
        self.waypoint_aliases = dict(DEFAULT_WAYPOINT_ALIASES)
        if waypoint_aliases:
            self.waypoint_aliases.update(
                {k.lower(): v for k, v in waypoint_aliases.items()}
            )

    @staticmethod
    def normalize(text: str) -> str:
        """Lowercase, strip punctuation, and collapse repeated whitespace."""
        cleaned = re.sub(r'[^a-z0-9\s]', ' ', text.lower())
        return re.sub(r'\s+', ' ', cleaned).strip()

    def parse(self, raw_text: str) -> VoiceCommand:
        """Parse recognized text into a structured VoiceCommand."""
        norm = self.normalize(raw_text)
        if not norm:
            return VoiceCommand(
                raw_text=raw_text,
                normalized_text=norm,
                intent=IntentType.UNKNOWN,
                confidence=0.0,
                reason='Empty transcript',
            )

        # Safety-critical stops bypass wake-word gating.
        if self._is_emergency_stop(norm):
            return VoiceCommand(
                raw_text=raw_text,
                normalized_text=norm,
                intent=IntentType.EMERGENCY_STOP,
                reason='Emergency stop triggered',
            )

        if self._matches_any(norm, ('stop', 'halt', 'freeze', 'brake', 'pause', 'wait')):
            return VoiceCommand(
                raw_text=raw_text,
                normalized_text=norm,
                intent=IntentType.STOP,
                reason='Stop command recognized',
            )

        # Enforce optional wake word for non-emergency commands.
        if self.wake_word:
            prefix = self.wake_word + ' '
            if norm == self.wake_word:
                return VoiceCommand(
                    raw_text=raw_text,
                    normalized_text=norm,
                    intent=IntentType.UNKNOWN,
                    confidence=0.5,
                    reason='Wake word detected without command',
                )
            if not norm.startswith(prefix):
                return VoiceCommand(
                    raw_text=raw_text,
                    normalized_text=norm,
                    intent=IntentType.UNKNOWN,
                    confidence=0.0,
                    reason=f'Wake word "{self.wake_word}" not present',
                )
            norm = norm[len(prefix):].strip()

        # Check Nav2 cancellation
        if self._matches_any(
            norm, ('cancel navigation', 'cancel goal', 'abort navigation', 'stop navigation')
        ):
            return VoiceCommand(
                raw_text=raw_text,
                normalized_text=norm,
                intent=IntentType.CANCEL_NAV,
                reason='Navigation goal cancellation requested',
            )

        # Check autonomous waypoint navigation
        waypoint = self._extract_waypoint(norm)
        if waypoint is not None:
            return VoiceCommand(
                raw_text=raw_text,
                normalized_text=norm,
                intent=IntentType.NAV_WAYPOINT,
                waypoint=waypoint,
                reason=f'Autonomous Nav2 goal -> {waypoint}',
            )

        # Speed adjustments
        if self._matches_any(norm, ('faster', 'speed up', 'increase speed', 'go faster')):
            self.linear_speed = min(self.max_linear_speed, self.linear_speed + 0.04)
            return VoiceCommand(
                raw_text=raw_text,
                normalized_text=norm,
                intent=IntentType.SPEED_UP,
                linear_x=self.linear_speed,
                reason=f'Linear speed increased to {self.linear_speed:.2f} m/s',
            )

        if self._matches_any(norm, ('slower', 'slow down', 'decrease speed', 'go slower')):
            self.linear_speed = max(self.min_linear_speed, self.linear_speed - 0.04)
            return VoiceCommand(
                raw_text=raw_text,
                normalized_text=norm,
                intent=IntentType.SLOW_DOWN,
                linear_x=self.linear_speed,
                reason=f'Linear speed decreased to {self.linear_speed:.2f} m/s',
            )

        # Combined diagonal teleop commands
        if self._matches_any(norm, ('forward left', 'veer left', 'curve left')):
            return VoiceCommand(
                raw_text=raw_text,
                normalized_text=norm,
                intent=IntentType.MOVE,
                linear_x=self.linear_speed * 0.8,
                angular_z=self.angular_speed * 0.6,
                reason='Forward + left arc',
            )

        if self._matches_any(norm, ('forward right', 'veer right', 'curve right')):
            return VoiceCommand(
                raw_text=raw_text,
                normalized_text=norm,
                intent=IntentType.MOVE,
                linear_x=self.linear_speed * 0.8,
                angular_z=-self.angular_speed * 0.6,
                reason='Forward + right arc',
            )

        # Core directional teleop commands
        if self._matches_any(
            norm, ('forward', 'go forward', 'move forward', 'go ahead', 'ahead', 'straight', 'advance')
        ):
            return VoiceCommand(
                raw_text=raw_text,
                normalized_text=norm,
                intent=IntentType.MOVE,
                linear_x=self.linear_speed,
                angular_z=0.0,
                reason='Move forward',
            )

        if self._matches_any(
            norm, ('backward', 'back', 'go back', 'move back', 'go backward', 'reverse', 'back up')
        ):
            return VoiceCommand(
                raw_text=raw_text,
                normalized_text=norm,
                intent=IntentType.MOVE,
                linear_x=-self.linear_speed * 0.75,
                angular_z=0.0,
                reason='Move backward',
            )

        if self._matches_any(
            norm, ('left', 'turn left', 'rotate left', 'spin left', 'go left')
        ):
            return VoiceCommand(
                raw_text=raw_text,
                normalized_text=norm,
                intent=IntentType.MOVE,
                linear_x=0.0,
                angular_z=self.angular_speed,
                reason='Rotate left',
            )

        if self._matches_any(
            norm, ('right', 'turn right', 'rotate right', 'spin right', 'go right')
        ):
            return VoiceCommand(
                raw_text=raw_text,
                normalized_text=norm,
                intent=IntentType.MOVE,
                linear_x=0.0,
                angular_z=-self.angular_speed,
                reason='Rotate right',
            )

        return VoiceCommand(
            raw_text=raw_text,
            normalized_text=norm,
            intent=IntentType.UNKNOWN,
            confidence=0.0,
            reason=f'Unrecognized voice command: "{norm}"',
        )

    @staticmethod
    def _matches_any(norm_text: str, phrases: tuple) -> bool:
        return norm_text in phrases

    @staticmethod
    def _is_emergency_stop(norm_text: str) -> bool:
        return norm_text in ('emergency stop', 'e stop', 'estop', 'kill', 'abort')

    def _extract_waypoint(self, norm_text: str) -> Optional[str]:
        """Match phrases like 'go to kitchen' or 'return home' to a known waypoint."""
        if norm_text in ('return home', 'go home', 'back home'):
            return 'home'

        prefixes = (
            'go to ',
            'navigate to ',
            'move to ',
            'head to ',
            'drive to ',
            'return to ',
        )
        for prefix in prefixes:
            if norm_text.startswith(prefix):
                target = norm_text[len(prefix):].strip()
                target = re.sub(r'^(the|a|an)\s+', '', target)
                if target in self.waypoint_aliases:
                    return self.waypoint_aliases[target]
        return None

    def get_vosk_grammar(self) -> str:
        """
        Return a JSON-encoded constrained vocabulary grammar for Vosk.

        Constraining Vosk's decoder vocabulary to TARS navigation commands
        dramatically increases recognition accuracy and reduces false triggers.
        """
        base_phrases: List[str] = [
            'forward', 'go forward', 'move forward', 'go ahead', 'straight',
            'backward', 'go back', 'move back', 'reverse', 'back up',
            'left', 'turn left', 'rotate left',
            'right', 'turn right', 'rotate right',
            'forward left', 'forward right',
            'stop', 'halt', 'freeze', 'brake', 'emergency stop',
            'faster', 'speed up', 'slower', 'slow down',
            'go home', 'return home',
            'cancel navigation', 'cancel goal', 'abort navigation',
        ]
        for alias in sorted(self.waypoint_aliases.keys()):
            base_phrases.append(f'go to {alias}')
            base_phrases.append(f'navigate to {alias}')

        if self.wake_word:
            wake_phrases = [f'{self.wake_word} {p}' for p in base_phrases]
            # Always keep bare emergency/stop phrases active for safety
            wake_phrases.extend(['stop', 'halt', 'emergency stop', self.wake_word])
            phrases = sorted(set(wake_phrases))
        else:
            phrases = sorted(set(base_phrases))

        phrases.append('[unk]')
        return json.dumps(phrases)
