"""Formation geometry for the leader-follower swarm.

Offsets are FRD (forward, right, down) relative to the leader, in metres.
Slot 0 is always the leader. Pure Python (no rclpy, no numpy).
"""
import math
from typing import Sequence

from swarm_agent.frames import Vec3

SHAPES = ("line", "column", "v", "ring")


def formation_offsets(shape: str, n: int, spacing: float) -> list[Vec3]:
    """FRD offsets of n slots relative to the leader; index 0 is the leader (0, 0, 0).

    line: abreast, alternating right (+) / left (-), k = (i + 1) // 2 -> (0, +-k*s, 0).
    column: in trail behind the leader -> (-i*s, 0, 0).
    v: row r = (i + 1) // 2, alternating right/left -> (-r*s, +-r*s, 0).
    Odd slot index -> right (+), even -> left (-).
    ring: leader in the centre, m = n - 1 followers evenly on one circle of radius
    R = max(s, s / (2 sin(pi/m))) (neighbour spacing >= s; m = 1 -> R = s). Slot i has
    angle th = pi - (pi/m if m is even else 0) + 2 pi (i-1)/m, measured from forward
    towards right, -> (R cos th, R sin th, 0). Slot 1 is directly behind for odd m
    (m = 2: right, then left); the layout is mirror-symmetric about the flight axis.
    """
    if shape not in SHAPES:
        raise ValueError(f"unknown formation shape: {shape!r}")
    if n < 1:
        raise ValueError("n must be >= 1")
    s = float(spacing)
    offsets: list[Vec3] = [(0.0, 0.0, 0.0)]
    if shape == "ring":
        m = n - 1
        if m == 0:
            return offsets
        radius = s if m == 1 else max(s, s / (2.0 * math.sin(math.pi / m)))
        start = math.pi - (math.pi / m if m % 2 == 0 else 0.0)
        for i in range(1, n):
            th = start + 2.0 * math.pi * (i - 1) / m
            offsets.append((radius * math.cos(th), radius * math.sin(th), 0.0))
        return offsets
    for i in range(1, n):
        k = (i + 1) // 2
        side = 1.0 if i % 2 == 1 else -1.0
        if shape == "line":
            offsets.append((0.0, side * k * s, 0.0))
        elif shape == "column":
            offsets.append((-i * s, 0.0, 0.0))
        else:
            offsets.append((-k * s, side * k * s, 0.0))
    return offsets


def slot_index(agent_id: int, agent_ids: Sequence[int], leader_id: int) -> int:
    """Leader -> 0; other agents sorted by ascending id -> 1..n-1."""
    if agent_id not in agent_ids:
        raise ValueError(f"agent {agent_id} not in {list(agent_ids)}")
    if agent_id == leader_id:
        return 0
    followers = sorted(a for a in set(agent_ids) if a != leader_id)
    return followers.index(agent_id) + 1


def follower_setpoint(
    leader_pos_ned: Sequence[float],
    leader_yaw: float,
    offset_frd: Sequence[float],
    rotate_with_leader: bool,
) -> Vec3:
    """World NED target of a slot: leader position + offset.

    With rotate_with_leader the FRD offset is rotated by the leader yaw
    (rad, from north towards east); otherwise it is added as (N, E, D).
    """
    f, r, d = offset_frd[0], offset_frd[1], offset_frd[2]
    if rotate_with_leader:
        c, s = math.cos(leader_yaw), math.sin(leader_yaw)
        n_off, e_off = c * f - s * r, s * f + c * r
    else:
        n_off, e_off = f, r
    return (
        float(leader_pos_ned[0] + n_off),
        float(leader_pos_ned[1] + e_off),
        float(leader_pos_ned[2] + d),
    )


def formation_error(
    positions: dict[int, Vec3], targets: dict[int, Vec3]
) -> tuple[float, float]:
    """(rms, max) of per-agent Euclidean distance over common keys; none -> (0.0, 0.0)."""
    dists = [math.dist(positions[k], targets[k]) for k in positions.keys() & targets.keys()]
    if not dists:
        return (0.0, 0.0)
    return (math.sqrt(sum(d * d for d in dists) / len(dists)), max(dists))
