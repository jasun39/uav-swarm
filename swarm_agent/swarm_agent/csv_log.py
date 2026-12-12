"""CSV logging helpers for swarm metrics. Pure Python (no rclpy)."""
import csv
import os

from swarm_agent.formation import formation_offsets, follower_setpoint, slot_index
from swarm_agent.frames import Vec3

CSV_HEADER = ["t", "agent_id", "role", "leader_id", "flight_state",
              "x", "y", "z", "vx", "vy", "vz", "yaw", "battery", "seq"]
FORMATION_HEADER = ["t", "leader_id", "n_agents", "rms_error", "max_error"]


def state_row(t: float, msg) -> list:
    """One states.csv row (order of CSV_HEADER); t = receive time in seconds."""
    return [t, msg.agent_id, msg.role, msg.leader_id, msg.flight_state,
            msg.position_ned[0], msg.position_ned[1], msg.position_ned[2],
            msg.velocity_ned[0], msg.velocity_ned[1], msg.velocity_ned[2],
            msg.yaw, msg.battery_remaining, msg.seq]


def formation_targets(states: dict, leader_id: int, shape: str, spacing: float,
                      rotate_with_leader: bool) -> dict[int, Vec3]:
    """World NED target of every follower, from the latest state of each agent.

    Slots are assigned from sorted(states), like the agents do from swarm_ids.
    Known limitation: if an agent never published, it is missing from `states`
    and the slots shift relative to the agents' own swarm_ids.
    Returns {} if the leader's state is unknown.
    """
    if leader_id not in states:
        return {}
    agent_ids = sorted(states)
    offsets = formation_offsets(shape, len(agent_ids), spacing)
    leader = states[leader_id]
    return {
        a: follower_setpoint(leader.position_ned, leader.yaw,
                             offsets[slot_index(a, agent_ids, leader_id)],
                             rotate_with_leader)
        for a in agent_ids if a != leader_id
    }


class CsvLogger:
    """Opens <log_dir>/<prefix>_states.csv and _formation.csv, flushes every row."""

    def __init__(self, log_dir: str, prefix: str):
        os.makedirs(log_dir, exist_ok=True)
        self.states_path = os.path.join(log_dir, f"{prefix}_states.csv")
        self.formation_path = os.path.join(log_dir, f"{prefix}_formation.csv")
        self._files = []
        try:
            self._states = self._open(self.states_path, CSV_HEADER)
            self._formation = self._open(self.formation_path, FORMATION_HEADER)
        except Exception:
            self.close()
            raise

    def _open(self, path, header):
        f = open(path, "w", newline="")
        self._files.append(f)
        w = csv.writer(f)
        w.writerow(header)
        f.flush()
        return w

    def write_state(self, row: list) -> None:
        self._states.writerow(row)
        self._files[0].flush()

    def write_formation(self, row: list) -> None:
        self._formation.writerow(row)
        self._files[1].flush()

    def close(self) -> None:
        for f in self._files:
            f.close()
        self._files = []

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()
