"""Frame conversions between per-drone local NED and the shared world NED.

Conventions: positions in metres, angles in radians. Each drone's PX4 local
NED frame has its origin at its spawn point; the world NED frame is shared by
the whole swarm. Pure Python (no rclpy, no numpy).
"""
import math
from typing import Sequence

Vec3 = tuple[float, float, float]

_TWO_PI = 2.0 * math.pi


def enu_spawn_to_ned_origin(x_enu: float, y_enu: float) -> Vec3:
    """Spawn point given in ENU (x east, y north) -> world NED origin of the drone."""
    return (float(y_enu), float(x_enu), 0.0)


def local_to_world(local_ned: Sequence[float], origin_ned: Sequence[float]) -> Vec3:
    """Drone-local NED position -> world NED (origin_ned is the drone's origin in world NED)."""
    return (
        float(local_ned[0] + origin_ned[0]),
        float(local_ned[1] + origin_ned[1]),
        float(local_ned[2] + origin_ned[2]),
    )


def world_to_local(world_ned: Sequence[float], origin_ned: Sequence[float]) -> Vec3:
    """World NED position -> drone-local NED (inverse of local_to_world)."""
    return (
        float(world_ned[0] - origin_ned[0]),
        float(world_ned[1] - origin_ned[1]),
        float(world_ned[2] - origin_ned[2]),
    )


def ned_to_enu(v: Sequence[float]) -> Vec3:
    """NED vector (N, E, D) -> ENU vector (E, N, U)."""
    return (float(v[1]), float(v[0]), float(-v[2]))


def wrap_angle(a: float) -> float:
    """Wrap an angle in radians to the half-open interval (-pi, pi]."""
    w = math.fmod(a + math.pi, _TWO_PI)
    if w <= 0.0:
        w += _TWO_PI
    return w - math.pi
