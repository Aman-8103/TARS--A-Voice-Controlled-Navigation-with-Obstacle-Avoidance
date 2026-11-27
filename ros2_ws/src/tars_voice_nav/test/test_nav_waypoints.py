"""Unit tests for WaypointRegistry and quaternion conversion."""

import math
import os
import sys

sys.path.insert(
    0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
)

from tars_voice_nav.core.nav_waypoints import WaypointRegistry, yaw_to_quaternion


def test_load_waypoints_yaml():
    pkg_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
    yaml_path = os.path.join(pkg_dir, 'config', 'waypoints.yaml')
    reg = WaypointRegistry.from_yaml(yaml_path)

    assert set(reg.names()) == {
        'charging_dock',
        'home',
        'kitchen',
        'office',
        'warehouse',
    }
    kitchen = reg.get('Kitchen')
    assert kitchen is not None
    assert math.isclose(kitchen.x, 3.2)
    assert math.isclose(kitchen.y, 2.4)


def test_load_9_ward_waypoints_yaml():
    pkg_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
    yaml_path = os.path.join(pkg_dir, 'config', 'waypoints_wards.yaml')
    reg = WaypointRegistry.from_yaml(yaml_path)

    assert set(reg.names()) == {
        'home',
        'office',
        'kitchen',
        'house',
        'school',
        'office_2',
        'hospital',
        'market',
        'shop',
        'playground',
    }


def test_yaw_to_quaternion():
    qx, qy, qz, qw = yaw_to_quaternion(math.pi / 2.0)
    assert qx == 0.0 and qy == 0.0
    assert math.isclose(qz, math.sqrt(0.5), rel_tol=1e-5)
    assert math.isclose(qw, math.sqrt(0.5), rel_tol=1e-5)
