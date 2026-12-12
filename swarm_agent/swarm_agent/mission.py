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


def step_toward(current: Vec3, goal: Vec3, max_step: float) -> Vec3:
    """Move `current` toward `goal` by at most `max_step` metres (3D straight line).

    Returns `goal` exactly when it lies within `max_step`.
    """
    if max_step < 0:
        raise ValueError(f"max_step must be >= 0, got {max_step}")
    dist = math.dist(current, goal)
    if dist <= max_step:
        return (float(goal[0]), float(goal[1]), float(goal[2]))
    k = max_step / dist
    return (current[0] + (goal[0] - current[0]) * k,
            current[1] + (goal[1] - current[1]) * k,
            current[2] + (goal[2] - current[2]) * k)


class SpeedLimitedTarget:
    """A 'carrot' that chases a goal at no more than `speed_mps`.

    The first update after reset() only stores the time and returns the start;
    dt is clamped to [0, max_dt_s] so a stalled timer cannot cause a jump.
    """

    def __init__(self, speed_mps: float, max_dt_s: float = 0.2):
        if speed_mps <= 0:
            raise ValueError(f"speed_mps must be > 0, got {speed_mps}")
        self._speed = float(speed_mps)
        self._max_dt = float(max_dt_s)
        self._pos: Vec3 = (0.0, 0.0, 0.0)
        self._last_s: float | None = None

    def reset(self, start: Vec3) -> None:
        self._pos = (float(start[0]), float(start[1]), float(start[2]))
        self._last_s = None

    def update(self, goal: Vec3, now_s: float) -> Vec3:
        if self._last_s is not None:
            dt = min(max(now_s - self._last_s, 0.0), self._max_dt)
            self._pos = step_toward(self._pos, goal, self._speed * dt)
        self._last_s = now_s
        return self._pos
