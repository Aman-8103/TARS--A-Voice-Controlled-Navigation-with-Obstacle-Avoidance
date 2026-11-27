"""Unit tests for LidarObstacleAvoidance sector parsing and safety shield."""

import math
import os
import sys

sys.path.insert(
    0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
)

from tars_voice_nav.core.obstacle_avoidance import (
    AvoidanceConfig,
    LidarObstacleAvoidance,
    SafetyState,
)


def _make_uniform_scan(distance: float, num_beams: int = 360) -> list:
    return [distance] * num_beams


def test_clear_path_passes_velocity():
    avoidance = LidarObstacleAvoidance(AvoidanceConfig())
    ranges = _make_uniform_scan(2.5)
    sectors = avoidance.analyze_scan(ranges, angle_min=0.0, angle_increment=2 * math.pi / 360)
    out = avoidance.compute_safe_velocity(0.18, 0.0, sectors)

    assert out.state == SafetyState.CLEAR
    assert not out.override_active
    assert math.isclose(out.linear_x, 0.18, rel_tol=1e-3)


def test_front_stop_triggers_avoidance_toward_open_side():
    avoidance = LidarObstacleAvoidance(AvoidanceConfig(stop_distance=0.35))
    ranges = _make_uniform_scan(2.5)
    # Place obstacle directly ahead (angle ~ 0 rad) at 0.28m
    for idx in list(range(0, 15)) + list(range(345, 360)):
        ranges[idx] = 0.28
    # Block right side slightly closer than left side so robot should steer LEFT (+angular_z)
    for idx in range(280, 330):
        ranges[idx] = 0.60

    sectors = avoidance.analyze_scan(ranges, angle_min=0.0, angle_increment=2 * math.pi / 360)
    out = avoidance.compute_safe_velocity(0.18, 0.0, sectors)

    assert out.state == SafetyState.AVOIDING
    assert out.override_active
    assert out.linear_x == 0.0
    assert out.angular_z > 0.0


def test_caution_zone_scales_speed_and_steers():
    avoidance = LidarObstacleAvoidance(
        AvoidanceConfig(stop_distance=0.35, caution_distance=0.70)
    )
    ranges = _make_uniform_scan(2.5)
    # Obstacle at 0.50m directly ahead
    for idx in list(range(0, 10)) + list(range(350, 360)):
        ranges[idx] = 0.50
    # Left side blocked at 0.55m -> should steer RIGHT (-angular_z)
    for idx in range(30, 80):
        ranges[idx] = 0.55

    sectors = avoidance.analyze_scan(ranges, angle_min=0.0, angle_increment=2 * math.pi / 360)
    out = avoidance.compute_safe_velocity(0.20, 0.0, sectors)

    assert out.state == SafetyState.CAUTION
    assert out.override_active
    assert 0.0 < out.linear_x < 0.20
    assert out.angular_z < 0.0


def test_boxed_in_triggers_emergency_stop():
    avoidance = LidarObstacleAvoidance(AvoidanceConfig(stop_distance=0.35))
    ranges = _make_uniform_scan(0.25)
    sectors = avoidance.analyze_scan(ranges, angle_min=0.0, angle_increment=2 * math.pi / 360)
    out = avoidance.compute_safe_velocity(0.18, 0.0, sectors)

    assert out.state == SafetyState.EMERGENCY_STOP
    assert out.linear_x == 0.0
    assert out.angular_z == 0.0


def test_rear_obstacle_blocks_reverse():
    avoidance = LidarObstacleAvoidance(AvoidanceConfig(rear_stop_distance=0.30))
    ranges = _make_uniform_scan(2.5)
    # Rear sector is around 180 deg (index 165..195)
    for idx in range(165, 195):
        ranges[idx] = 0.22

    sectors = avoidance.analyze_scan(ranges, angle_min=0.0, angle_increment=2 * math.pi / 360)
    out = avoidance.compute_safe_velocity(-0.15, 0.0, sectors)

    assert out.state == SafetyState.EMERGENCY_STOP
    assert out.override_active
    assert out.linear_x == 0.0


def test_invalid_scan_values_ignored():
    avoidance = LidarObstacleAvoidance(AvoidanceConfig())
    ranges = [float('nan'), float('inf'), 0.01, 10.0] + [2.0] * 356
    sectors = avoidance.analyze_scan(
        ranges, angle_min=0.0, angle_increment=2 * math.pi / 360,
        range_min=0.12, range_max=3.50,
    )
    assert math.isclose(sectors.front, 2.0, rel_tol=1e-3)
