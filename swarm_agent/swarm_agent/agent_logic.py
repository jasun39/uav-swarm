"""Target selection and leader tracking for a drone agent. Pure Python (no rclpy)."""
from dataclasses import dataclass
from typing import Optional

from swarm_agent.flight_state_machine import FlightState
from swarm_agent.formation import follower_setpoint
from swarm_agent.frames import Vec3


@dataclass
class LeaderInfo:
    agent_id: int
    position_ned: Vec3
    yaw: float
    received_s: float
    airborne: bool = True


class LeaderTracker:
    """Keeps the latest state of the leader; ignores own and other agents' states."""

    def __init__(self, own_id: int, leader_id: int):
        self._own_id = own_id
        self._leader_id = leader_id
        self._latest: Optional[LeaderInfo] = None

    def update(self, msg_agent_id: int, position_ned: Vec3, yaw: float,
               now_s: float, airborne: bool = True) -> None:
        if msg_agent_id != self._leader_id or msg_agent_id == self._own_id:
            return
        self._latest = LeaderInfo(msg_agent_id, tuple(position_ned), yaw, now_s, airborne)

    def latest(self) -> Optional[LeaderInfo]:
        return self._latest


def compute_target(state: FlightState, is_leader: bool, hold_pos: Vec3,
                   takeoff_alt: float, leader: Optional[LeaderInfo], now_s: float,
                   leader_timeout_s: float, mission_target: Optional[Vec3],
                   offset_frd: Vec3, rotate_with_leader: bool) -> tuple[Vec3, bool]:
    """World-NED target position and `leader_ok`.

    A follower is ok iff it has a leader state no older than leader_timeout_s;
    the leader itself is always ok. Without a fresh leader a follower holds hold_pos.
    """
    leader_ok = is_leader or (
        leader is not None and leader.airborne
        and now_s - leader.received_s <= leader_timeout_s)

    if state in (FlightState.ARMING, FlightState.TAKING_OFF):
        return (hold_pos[0], hold_pos[1], -takeoff_alt), leader_ok
    if state in (FlightState.HOVER, FlightState.MISSION):
        if is_leader:
            if state == FlightState.MISSION and mission_target is not None:
                return mission_target, leader_ok
            return hold_pos, leader_ok
        if leader_ok:
            return follower_setpoint(leader.position_ned, leader.yaw, offset_frd,
                                     rotate_with_leader), leader_ok
        return hold_pos, leader_ok
    return hold_pos, leader_ok


class LeaderLossMonitor:
    """Detects real losses / regains of a usable leader while HOVER/MISSION.

    step() returns 'stale' (loss, or entering HOVER/MISSION without a usable
    leader; once), 'regained' (False->True while in HOVER/MISSION) or None.
    Outside HOVER/MISSION the memory is reset, so re-entering with a usable
    leader logs nothing.
    """

    def __init__(self) -> None:
        self._prev_ok: Optional[bool] = None

    def step(self, in_follow_states: bool, leader_ok: bool) -> Optional[str]:
        if not in_follow_states:
            self._prev_ok = None
            return None
        prev, self._prev_ok = self._prev_ok, leader_ok
        if leader_ok == prev:
            return None
        if leader_ok:
            return 'regained' if prev is False else None
        return 'stale'
