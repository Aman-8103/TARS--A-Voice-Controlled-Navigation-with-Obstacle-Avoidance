"""Named waypoint registry and quaternion utilities for Nav2 goals."""

from dataclasses import dataclass
import math
from typing import Dict, List, Optional, Tuple
import yaml


@dataclass(frozen=True)
class Waypoint:
    """Named 2D navigation pose in the map coordinate frame."""

    name: str
    x: float
    y: float
    yaw: float = 0.0
    description: str = ''


def yaw_to_quaternion(yaw: float) -> Tuple[float, float, float, float]:
    """Convert planar yaw angle (radians) to (x, y, z, w) quaternion."""
    half = 0.5 * yaw
    return (0.0, 0.0, math.sin(half), math.cos(half))


class WaypointRegistry:
    """Loads and resolves named map waypoints from YAML configuration."""

    def __init__(self, waypoints: Optional[Dict[str, Waypoint]] = None) -> None:
        self._waypoints: Dict[str, Waypoint] = dict(waypoints or {})

    @classmethod
    def from_yaml(cls, yaml_path: str) -> 'WaypointRegistry':
        """Load waypoints from a ROS 2 waypoints.yaml file."""
        with open(yaml_path, 'r', encoding='utf-8') as f:
            raw = yaml.safe_load(f) or {}

        entries = raw.get('waypoints', {})
        waypoints: Dict[str, Waypoint] = {}
        for name, coords in entries.items():
            key = str(name).strip().lower()
            waypoints[key] = Waypoint(
                name=key,
                x=float(coords['x']),
                y=float(coords['y']),
                yaw=float(coords.get('yaw', 0.0)),
                description=str(coords.get('description', '')),
            )
        return cls(waypoints)

    def get(self, name: str) -> Optional[Waypoint]:
        """Look up a waypoint by canonical name (case-insensitive)."""
        return self._waypoints.get(name.strip().lower())

    def names(self) -> List[str]:
        """Return sorted list of registered waypoint names."""
        return sorted(self._waypoints.keys())
