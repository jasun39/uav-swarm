"""Swarm monitor: logs every AgentState and the sampled formation error to CSV.

Usage:
    ros2 run swarm_agent swarm_monitor --ros-args -p log_dir:=~/swarm_logs
"""
import os
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from swarm_interfaces.msg import AgentState

from swarm_agent.csv_log import (CsvLogger, formation_targets, state_row)
from swarm_agent.flight_state_machine import FlightState
from swarm_agent.formation import SHAPES, formation_error


class SwarmMonitor(Node):
    def __init__(self):
        super().__init__("swarm_monitor")
        shape = self.declare_parameter("formation_shape", "v").value
        spacing = self.declare_parameter("formation_spacing", 3.0).value
        rotate = self.declare_parameter("rotate_with_leader", True).value
        log_dir = self.declare_parameter("log_dir", "~/swarm_logs").value
        sample_hz = self.declare_parameter("sample_hz", 10.0).value
        leader_id = self.declare_parameter("leader_id", 1).value
        topic = self.declare_parameter("state_topic", "/swarm/agent_state").value
        if shape not in SHAPES:
            raise ValueError(f"formation_shape must be one of {SHAPES}, got {shape!r}")
        if sample_hz <= 0.0:
            raise ValueError(f"sample_hz must be > 0, got {sample_hz}")
        self._shape, self._spacing, self._rotate = shape, float(spacing), bool(rotate)
        self._leader_id = int(leader_id)
        self._latest: dict[int, AgentState] = {}
        try:
            self._log = CsvLogger(os.path.expanduser(log_dir),
                                  time.strftime("%Y%m%d-%H%M%S"))
        except OSError as exc:
            raise ValueError(f"cannot open log files in {log_dir!r}: {exc}") from exc
        self.get_logger().info(f"states log: {self._log.states_path}")
        self.get_logger().info(f"formation log: {self._log.formation_path}")
        self.create_subscription(AgentState, topic, self._on_state, 100)
        self.create_timer(1.0 / sample_hz, self._sample)

    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_state(self, msg: AgentState) -> None:
        self._latest[msg.agent_id] = msg
        self._log.write_state(state_row(self._now_s(), msg))

    def _sample(self) -> None:
        targets = formation_targets(self._latest, self._leader_id, self._shape,
                                    self._spacing, self._rotate)
        positions = {
            a: tuple(self._latest[a].position_ned) for a in targets
            if self._latest[a].flight_state == FlightState.MISSION}
        if not positions:
            return
        rms, worst = formation_error(positions, targets)
        self._log.write_formation(
            [self._now_s(), self._leader_id, len(positions), rms, worst])

    def close(self) -> None:
        self._log.close()


def main(args=None) -> int:
    rclpy.init(args=args)
    node = None
    try:
        try:
            node = SwarmMonitor()
        except ValueError as exc:
            print(f"swarm_monitor: configuration error: {exc}")
            return 2
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
