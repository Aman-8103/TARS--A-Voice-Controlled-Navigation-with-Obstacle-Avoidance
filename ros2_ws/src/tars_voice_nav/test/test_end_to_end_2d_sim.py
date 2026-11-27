"""End-to-end 2D closed-loop verification tests using simulated LiDAR and arena."""

from dataclasses import dataclass
import math
import os
import sys
from typing import Dict, List, Tuple

sys.path.insert(
    0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
)

from tars_voice_nav.core.intent_parser import IntentType, VoiceIntentParser
from tars_voice_nav.core.obstacle_avoidance import (
    AvoidanceConfig,
    LidarObstacleAvoidance,
)


BOXES: List[Tuple[float, float, float, float]] = [
    (0.0, 4.0, 10.2, 0.2),
    (0.0, -4.0, 10.2, 0.2),
    (5.0, 0.0, 0.2, 8.0),
    (-5.0, 0.0, 0.2, 8.0),
    (0.0, 2.5, 0.2, 2.4),
    (0.0, -2.5, 0.2, 2.4),
    (1.6, 0.0, 0.5, 0.7),
    (-1.8, 0.6, 0.6, 0.6),
]
CYLINDERS: List[Tuple[float, float, float]] = [
    (2.0, 1.6, 0.3),
    (1.8, -1.6, 0.3),
    (-2.0, -1.5, 0.3),
]
ROBOT_RADIUS = 0.105


def _clearance(x: float, y: float) -> float:
    min_d = 10.0
    for cx, cy, sx, sy in BOXES:
        d = math.hypot(max(abs(x - cx) - sx * 0.5, 0.0), max(abs(y - cy) - sy * 0.5, 0.0))
        min_d = min(min_d, d)
    for cx, cy, rad in CYLINDERS:
        min_d = min(min_d, max(0.0, math.hypot(x - cx, y - cy) - rad))
    return min_d


def _raycast_lidar(rx: float, ry: float, ryaw: float, num_beams: int = 360) -> List[float]:
    ranges: List[float] = []
    step_inc = (2.0 * math.pi) / num_beams
    for i in range(num_beams):
        ang = ryaw + i * step_inc
        ux, uy = math.cos(ang), math.sin(ang)
        t = 0.12
        hit = float('inf')
        for _ in range(45):
            d = _clearance(rx + t * ux, ry + t * uy)
            if d < 0.01:
                hit = t
                break
            t += max(0.02, d * 0.9)
            if t >= 3.50:
                break
        ranges.append(hit)
    return ranges


@dataclass
class _SimStep:
    state: str


def _run_sim(
    command_schedule: List[Tuple[float, str]],
    duration_s: float = 14.0,
    start_pose: Tuple[float, float, float] = (0.0, 0.0, 0.0),
) -> Dict[str, object]:
    parser = VoiceIntentParser(linear_speed=0.36, angular_speed=1.10)
    avoidance = LidarObstacleAvoidance(
        AvoidanceConfig(stop_distance=0.40, caution_distance=0.80, clear_distance=0.95, max_linear_vel=0.45)
    )
    dt = 0.05
    x, y, yaw = start_pose
    cmd_v, cmd_w = 0.0, 0.0
    idx = 0
    collisions = 0
    min_gap = 10.0
    override_steps = 0

    for k in range(int(duration_s / dt)):
        t = round(k * dt, 3)
        while idx < len(command_schedule) and t >= command_schedule[idx][0]:
            parsed = parser.parse(command_schedule[idx][1])
            if parsed.intent == IntentType.MOVE:
                cmd_v, cmd_w = parsed.linear_x, parsed.angular_z
            elif parsed.intent in (IntentType.STOP, IntentType.EMERGENCY_STOP):
                cmd_v, cmd_w = 0.0, 0.0
            idx += 1

        ranges = _raycast_lidar(x, y, yaw)
        sectors = avoidance.analyze_scan(ranges, 0.0, (2.0 * math.pi) / len(ranges), 0.12, 3.50)
        out = avoidance.compute_safe_velocity(cmd_v, cmd_w, sectors)

        x += out.linear_x * math.cos(yaw) * dt
        y += out.linear_x * math.sin(yaw) * dt
        yaw = (yaw + out.angular_z * dt + math.pi) % (2.0 * math.pi) - math.pi

        gap = _clearance(x, y) - ROBOT_RADIUS
        min_gap = min(min_gap, gap)
        if gap <= 0.0:
            collisions += 1
        if out.state.value in ('CAUTION', 'AVOIDING', 'EMERGENCY_STOP'):
            override_steps += 1

    return {
        'collisions': collisions,
        'min_surface_gap_m': min_gap,
        'final_pose': (x, y, yaw),
        'override_steps': override_steps,
    }


def test_voice_forward_into_box_avoids_without_collision():
    res = _run_sim(
        command_schedule=[(0.0, 'go forward'), (13.0, 'stop')],
        duration_s=14.0,
        start_pose=(0.0, 0.0, 0.0),
    )
    assert res['collisions'] == 0
    assert res['min_surface_gap_m'] > 0.05
    assert res['override_steps'] > 0
    final_x, final_y, _ = res['final_pose']
    assert abs(final_y) > 0.25 or final_x > 1.8


def test_multi_command_voice_sequence_collision_free():
    res = _run_sim(
        command_schedule=[
            (0.0, 'go forward'),
            (5.0, 'turn left'),
            (6.5, 'go forward'),
            (11.0, 'reverse'),
            (13.0, 'stop'),
        ],
        duration_s=14.0,
        start_pose=(-1.0, -0.5, 0.0),
    )
    assert res['collisions'] == 0
    assert res['min_surface_gap_m'] > 0.05
