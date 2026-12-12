"""Waypoint tracking for the leader. Pure Python (no rclpy)."""
import math
from typing import Sequence

from swarm_agent.frames import Vec3


def waypoints_from_flat(flat: Sequence[float]) -> list[Vec3]:
    """Flat [x, y, z, x, y, z, ...] -> list of (x, y, z)."""
    if len(flat) % 3 != 0:
        raise ValueError(f"waypoints length must be a multiple of 3, got {len(flat)}")
    return [(float(flat[i]), float(flat[i + 1]), float(flat[i + 2]))
            for i in range(0, len(flat), 3)]


class WaypointTracker:
    """Returns the current waypoint; advances once within the acceptance radius.

    After the last waypoint is reached the last one keeps being returned and
    `done` is True.
    """

    def __init__(self, waypoints: Sequence[Vec3], acceptance_radius_m: float):
        if len(waypoints) == 0:
            raise ValueError("waypoints must not be empty")
        self._wps = [(float(w[0]), float(w[1]), float(w[2])) for w in waypoints]
        self._radius = float(acceptance_radius_m)
        self._idx = 0
        self.done = False

    def reset(self) -> None:
        """Restart the route from the first waypoint."""
        self._idx = 0
        self.done = False

    def target(self, pos_ned: Sequence[float]) -> Vec3:
        if not self.done and math.dist(pos_ned, self._wps[self._idx]) <= self._radius:
            if self._idx == len(self._wps) - 1:
                self.done = True
            else:
                self._idx += 1
        return self._wps[self._idx]
