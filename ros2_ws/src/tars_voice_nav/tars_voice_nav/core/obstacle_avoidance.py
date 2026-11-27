"""LiDAR-based reactive obstacle avoidance and velocity safety shield."""

from dataclasses import dataclass
from enum import Enum
import math
from typing import Optional, Sequence


class SafetyState(str, Enum):
    """Operational safety state of the reactive LiDAR shield."""

    CLEAR = 'CLEAR'
    CAUTION = 'CAUTION'
    AVOIDING = 'AVOIDING'
    EMERGENCY_STOP = 'EMERGENCY_STOP'


@dataclass
class AvoidanceConfig:
    """Configuration thresholds for LiDAR sector obstacle avoidance."""

    stop_distance: float = 0.35
    caution_distance: float = 0.70
    clear_distance: float = 0.90
    rear_stop_distance: float = 0.30
    max_linear_vel: float = 0.22
    max_angular_vel: float = 1.20
    avoidance_angular_vel: float = 0.75
    avoidance_creep_vel: float = 0.05
    front_half_angle_deg: float = 35.0
    side_max_angle_deg: float = 105.0
    safety_enabled: bool = True


@dataclass
class SectorDistances:
    """Minimum valid LiDAR range (meters) in each directional sector."""

    front: float
    front_left: float
    front_right: float
    left: float
    right: float
    rear: float
    min_overall: float
    closest_angle_deg: float


@dataclass
class AvoidanceOutput:
    """Safe velocity output and diagnostic state produced by the safety shield."""

    linear_x: float
    angular_z: float
    state: SafetyState
    sectors: SectorDistances
    override_active: bool
    reason: str


def _wrap_angle_rad(angle: float) -> float:
    """Wrap angle in radians into [-pi, pi]."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


class LidarObstacleAvoidance:
    """
    Reactive LiDAR obstacle avoidance controller and safety multiplexer.

    Evaluates 360-degree LaserScan readings into directional sectors and
    modulates commanded (linear_x, angular_z) velocities to prevent collisions
    during both voice-teleoperated motion and autonomous navigation.
    """

    def __init__(self, config: Optional[AvoidanceConfig] = None) -> None:
        self.config = config or AvoidanceConfig()
        # Hysteresis memory (+1 = left, -1 = right) prevents oscillation when centered
        self._last_avoid_dir: int = 1
        self._current_state: SafetyState = SafetyState.CLEAR

    def analyze_scan(
        self,
        ranges: Sequence[float],
        angle_min: float,
        angle_increment: float,
        range_min: float = 0.12,
        range_max: float = 3.50,
    ) -> SectorDistances:
        """Partition a 2D LaserScan array into directional clearance sectors."""
        front_half = math.radians(self.config.front_half_angle_deg)
        side_max = math.radians(self.config.side_max_angle_deg)
        rear_min = math.radians(135.0)

        front = range_max
        front_left = range_max
        front_right = range_max
        left = range_max
        right = range_max
        rear = range_max
        min_overall = range_max
        closest_angle = 0.0

        for idx, raw_r in enumerate(ranges):
            if not math.isfinite(raw_r):
                continue
            if raw_r <= range_min or raw_r >= range_max:
                continue

            angle = _wrap_angle_rad(angle_min + idx * angle_increment)

            if raw_r < min_overall:
                min_overall = raw_r
                closest_angle = math.degrees(angle)

            if -front_half <= angle <= front_half:
                if raw_r < front:
                    front = raw_r
            if 0.0 < angle <= side_max:
                if raw_r < front_left and angle <= math.radians(65.0):
                    front_left = raw_r
                if raw_r < left and angle > front_half:
                    left = raw_r
            elif -side_max <= angle < 0.0:
                if raw_r < front_right and angle >= -math.radians(65.0):
                    front_right = raw_r
                if raw_r < right and angle < -front_half:
                    right = raw_r

            if abs(angle) >= rear_min:
                if raw_r < rear:
                    rear = raw_r

        return SectorDistances(
            front=front,
            front_left=front_left,
            front_right=front_right,
            left=left,
            right=right,
            rear=rear,
            min_overall=min_overall,
            closest_angle_deg=closest_angle,
        )

    def compute_safe_velocity(
        self,
        cmd_linear_x: float,
        cmd_angular_z: float,
        sectors: SectorDistances,
    ) -> AvoidanceOutput:
        """
        Compute collision-safe velocity commands given desired velocity and LiDAR sectors.

        Behavior:
        1. If safety shield is disabled, clamp and pass through.
        2. If commanding reverse motion, enforce rear_stop_distance guard.
        3. If commanding forward motion:
           - Below stop_distance: zero linear_x and pivot toward wider clearance.
           - Below caution_distance: proportionally scale linear_x and steer away.
           - Above clear_distance: reset avoidance hysteresis and pass through.
        """
        cmd_v = _clamp(
            cmd_linear_x, -self.config.max_linear_vel, self.config.max_linear_vel
        )
        cmd_w = _clamp(
            cmd_angular_z, -self.config.max_angular_vel, self.config.max_angular_vel
        )

        if not self.config.safety_enabled:
            return AvoidanceOutput(
                linear_x=cmd_v,
                angular_z=cmd_w,
                state=SafetyState.CLEAR,
                sectors=sectors,
                override_active=False,
                reason='Safety shield bypassed',
            )

        # Always report closest obstacle state even when stationary
        if abs(cmd_v) < 1e-4 and abs(cmd_w) < 1e-4:
            idle_state = (
                SafetyState.EMERGENCY_STOP
                if sectors.front <= self.config.stop_distance
                else (
                    SafetyState.CAUTION
                    if sectors.front <= self.config.caution_distance
                    else SafetyState.CLEAR
                )
            )
            self._current_state = idle_state
            return AvoidanceOutput(
                linear_x=0.0,
                angular_z=0.0,
                state=idle_state,
                sectors=sectors,
                override_active=False,
                reason='Stationary',
            )

        # Reverse protection
        if cmd_v < 0.0:
            if sectors.rear <= self.config.rear_stop_distance:
                self._current_state = SafetyState.EMERGENCY_STOP
                return AvoidanceOutput(
                    linear_x=0.0,
                    angular_z=0.0,
                    state=SafetyState.EMERGENCY_STOP,
                    sectors=sectors,
                    override_active=True,
                    reason=(
                        f'Rear obstacle at {sectors.rear:.2f}m <= '
                        f'{self.config.rear_stop_distance:.2f}m'
                    ),
                )
            self._current_state = SafetyState.CLEAR
            return AvoidanceOutput(
                linear_x=cmd_v,
                angular_z=cmd_w,
                state=SafetyState.CLEAR,
                sectors=sectors,
                override_active=False,
                reason='Reverse path clear',
            )

        # Forward / arc motion protection
        if cmd_v > 0.0:
            front_min = sectors.front
            # Critical close-range zone: stop forward progress and pivot to open side
            if front_min <= self.config.stop_distance:
                turn_dir = self._choose_turn_direction(sectors)
                # If both sides are also blocked, full emergency stop without pivoting
                if (
                    sectors.left <= self.config.stop_distance * 0.9
                    and sectors.right <= self.config.stop_distance * 0.9
                ):
                    self._current_state = SafetyState.EMERGENCY_STOP
                    return AvoidanceOutput(
                        linear_x=0.0,
                        angular_z=0.0,
                        state=SafetyState.EMERGENCY_STOP,
                        sectors=sectors,
                        override_active=True,
                        reason=f'Boxed in: front={front_min:.2f}m, sides blocked',
                    )

                self._current_state = SafetyState.AVOIDING
                return AvoidanceOutput(
                    linear_x=0.0,
                    angular_z=turn_dir * self.config.avoidance_angular_vel,
                    state=SafetyState.AVOIDING,
                    sectors=sectors,
                    override_active=True,
                    reason=(
                        f'Obstacle ahead at {front_min:.2f}m <= '
                        f'{self.config.stop_distance:.2f}m; pivoting '
                        f'{"left" if turn_dir > 0 else "right"}'
                    ),
                )

            # Caution zone: scale down forward speed & blend repulsive steering
            in_caution = (
                front_min <= self.config.caution_distance
                or (
                    self._current_state in (SafetyState.CAUTION, SafetyState.AVOIDING)
                    and front_min < self.config.clear_distance
                )
            )
            if in_caution:
                span = max(
                    0.05, self.config.caution_distance - self.config.stop_distance
                )
                ratio = _clamp(
                    (front_min - self.config.stop_distance) / span, 0.0, 1.0
                )
                safe_v = max(self.config.avoidance_creep_vel, cmd_v * ratio)
                turn_dir = self._choose_turn_direction(sectors)
                avoid_w = turn_dir * self.config.avoidance_angular_vel * (1.0 - 0.5 * ratio)
                safe_w = _clamp(
                    0.35 * cmd_w + avoid_w,
                    -self.config.max_angular_vel,
                    self.config.max_angular_vel,
                )
                self._current_state = SafetyState.CAUTION
                return AvoidanceOutput(
                    linear_x=safe_v,
                    angular_z=safe_w,
                    state=SafetyState.CAUTION,
                    sectors=sectors,
                    override_active=True,
                    reason=(
                        f'Caution: front={front_min:.2f}m, scaling v={safe_v:.2f} m/s '
                        f'and steering {"left" if turn_dir > 0 else "right"}'
                    ),
                )

        # In-place rotation (cmd_v == 0, cmd_w != 0) or unobstructed forward path
        self._current_state = SafetyState.CLEAR
        return AvoidanceOutput(
            linear_x=cmd_v,
            angular_z=cmd_w,
            state=SafetyState.CLEAR,
            sectors=sectors,
            override_active=False,
            reason='Path clear',
        )

    def _choose_turn_direction(self, sectors: SectorDistances) -> int:
        """
        Choose +1 (left/CCW) or -1 (right/CW) toward the more open side,
        using a 0.12 m hysteresis margin to prevent left-right chatter.
        """
        left_score = 0.6 * sectors.front_left + 0.4 * sectors.left
        right_score = 0.6 * sectors.front_right + 0.4 * sectors.right

        if abs(left_score - right_score) < 0.12:
            return self._last_avoid_dir

        self._last_avoid_dir = 1 if left_score > right_score else -1
        return self._last_avoid_dir
