"""Console summary of the swarm: one line per period with every agent's state.

Usage:
    ros2 run swarm_agent swarm_watch
    ros2 run swarm_agent swarm_watch --ros-args -p rate_hz:=2.0
"""
from typing import Mapping

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from swarm_interfaces.msg import AgentState

from swarm_agent.flight_state_machine import FlightState


def state_name(value: int) -> str:
    """FlightState name for a raw value, or '?<value>' if unknown."""
    try:
        return FlightState(value).name
    except ValueError:
        return f"?{value}"


def format_agent(msg, age_s: float, stale_after_s: float) -> str:
    """One agent's summary: id, role, state, armed flag, altitude, staleness."""
    role = "L" if msg.role == AgentState.ROLE_LEADER else "F"
    alt = -msg.position_ned[2] + 0.0  # + 0.0 turns -0.0 into 0.0
    stale = f" STALE {age_s:.1f}s" if age_s > stale_after_s else ""
    return (f"{msg.agent_id}{role} {state_name(msg.flight_state):<10} "
            f"{'ARM' if msg.armed else 'dis'} alt={alt:5.1f}{stale}")


def format_swarm(latest: Mapping[int, tuple], now_s: float,
                 stale_after_s: float) -> str:
    """Summary line for all agents, sorted by id. latest: id -> (msg, received_s)."""
    if not latest:
        return "no AgentState received yet"
    return " | ".join(
        format_agent(msg, now_s - received_s, stale_after_s)
        for _, (msg, received_s) in sorted(latest.items()))


class SwarmWatch(Node):
    def __init__(self):
        super().__init__("swarm_watch")
        topic = self.declare_parameter("state_topic", "/swarm/agent_state").value
        rate_hz = self.declare_parameter("rate_hz", 1.0).value
        self._stale_after_s = self.declare_parameter("stale_after_s", 1.0).value
        if rate_hz <= 0.0:
            raise ValueError(f"rate_hz must be > 0, got {rate_hz}")
        self._latest: dict[int, tuple] = {}
        self.create_subscription(AgentState, topic, self._on_state, 10)
        self.create_timer(1.0 / rate_hz, self._print)

    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_state(self, msg: AgentState) -> None:
        self._latest[msg.agent_id] = (msg, self._now_s())

    def _print(self) -> None:
        print(format_swarm(self._latest, self._now_s(), self._stale_after_s),
              flush=True)


def main(args=None) -> int:
    rclpy.init(args=args)
    node = None
    try:
        try:
            node = SwarmWatch()
        except ValueError as exc:
            print(f"swarm_watch: configuration error: {exc}")
            return 2
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
