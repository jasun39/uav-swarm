"""drone_agent: one drone, takeoff / hover / land via PX4 Offboard.

Position math is done in the shared world NED frame; setpoints are converted
to the drone's PX4-local NED frame right before sending.
"""
import os
import sys
from typing import Optional

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.exceptions import ParameterUninitializedException
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter

from swarm_agent.agent_logic import LeaderLossMonitor, LeaderTracker, compute_target
from swarm_agent.flight_state_machine import (
    CMD_TAKEOFF,
    FlightState,
    FlightStateMachine,
)
from swarm_agent.formation import formation_offsets, slot_index
from swarm_agent.frames import (
    enu_spawn_to_ned_origin,
    local_to_world,
    world_to_local,
)
from swarm_agent.mission import SpeedLimitedTarget, WaypointTracker, waypoints_from_flat
from swarm_agent.vehicle_interface import VehicleInterface, load_px4_topics
from swarm_interfaces.msg import AgentState, SwarmCommand

Vec3 = tuple[float, float, float]

# States in which the drone is airborne (takeoff yaw is kept).
_AIRBORNE_STATES = (
    FlightState.ARMING,
    FlightState.TAKING_OFF,
    FlightState.HOVER,
    FlightState.MISSION,
)

CONTROL_HZ = 20.0
STATE_HZ = 10.0


def should_capture_takeoff(prev: FlightState, new: FlightState) -> bool:
    """True only when the FSM actually entered ARMING (not for a duplicate TAKEOFF)."""
    return prev != FlightState.ARMING and new == FlightState.ARMING


def _bootstrap_agent_id(args=None) -> int:
    """Read agent_id (CLI / param-file overrides) via a throwaway node."""
    tmp = Node('drone_agent_bootstrap')
    try:
        tmp.declare_parameter('agent_id', 1)
        return int(tmp.get_parameter('agent_id').value)
    finally:
        tmp.destroy_node()


class DroneAgent(Node):
    def __init__(self, agent_id: int):
        super().__init__(f'drone_agent_{agent_id}')
        self._agent_id = agent_id
        p = self._declare_params()

        role = p['role']
        if role not in ('leader', 'follower'):
            raise ValueError(f"role must be 'leader' or 'follower', got {role!r}")
        self._role = AgentState.ROLE_LEADER if role == 'leader' else AgentState.ROLE_FOLLOWER
        self._leader_id = p['leader_id']

        swarm_ids = [int(i) for i in p['swarm_ids']]
        for name, value in (('agent_id', agent_id), ('leader_id', self._leader_id)):
            if value not in swarm_ids:
                raise ValueError(f'{name} {value} not in swarm_ids {swarm_ids}')
        self._is_leader = agent_id == self._leader_id
        self._offset_frd = formation_offsets(
            p['formation_shape'], len(swarm_ids), p['formation_spacing'])[
                slot_index(agent_id, swarm_ids, self._leader_id)]
        self._rotate_with_leader = bool(p['rotate_with_leader'])
        self._leader_timeout_s = float(p['leader_timeout_s'])
        waypoints = waypoints_from_flat(p['waypoints'])
        self._waypoints = (
            WaypointTracker(waypoints, p['acceptance_radius']) if waypoints else None)
        mission_speed = float(p['mission_speed'])
        if mission_speed <= 0:
            raise ValueError(f'mission_speed must be > 0, got {mission_speed}')
        self._carrot = SpeedLimitedTarget(mission_speed)
        self._leader_tracker = LeaderTracker(agent_id, self._leader_id)

        self._origin = enu_spawn_to_ned_origin(p['spawn_x_enu'], p['spawn_y_enu'])

        topics_file = p['px4_topics_file']
        if not topics_file:
            topics_file = os.path.join(
                get_package_share_directory('swarm_agent'), 'config', 'px4_topics.yaml')
        self._vehicle = VehicleInterface(self, agent_id, load_px4_topics(topics_file))
        self._fsm = FlightStateMachine(takeoff_alt_m=p['takeoff_alt'])

        self._takeoff_xy_yaw: Optional[tuple[float, float, float]] = None
        self._hold_pos: Optional[Vec3] = None
        self._loss_monitor = LeaderLossMonitor()
        self._last_state = self._fsm.state
        self._seq = 0

        self._state_pub = self.create_publisher(AgentState, p['state_pub_topic'], 10)
        self.create_subscription(AgentState, p['state_sub_topic'], self._on_agent_state, 10)
        self.create_subscription(SwarmCommand, p['command_topic'], self._on_command, 10)
        self.create_timer(1.0 / CONTROL_HZ, self._control_step)
        self.create_timer(1.0 / STATE_HZ, self._publish_state)
        self.get_logger().info(
            f'drone_agent_{agent_id} up: role={role}, origin_ned={self._origin}')

    def _declare_params(self) -> dict:
        defaults = {
            'spawn_x_enu': 0.0, 'spawn_y_enu': 0.0, 'role': 'follower',
            'leader_id': 1, 'swarm_ids': [1], 'formation_shape': 'v',
            'formation_spacing': 3.0, 'rotate_with_leader': True,
            'takeoff_alt': 5.0, 'acceptance_radius': 0.5, 'leader_timeout_s': 1.0,
            'mission_speed': 2.0,
            'state_pub_topic': '/swarm/agent_state',
            'state_sub_topic': '/swarm/agent_state',
            'command_topic': '/swarm/command', 'px4_topics_file': '',
        }
        for name, default in defaults.items():
            self.declare_parameter(name, default)
        self.declare_parameter('waypoints', Parameter.Type.DOUBLE_ARRAY)
        self.declare_parameter('agent_id', self._agent_id)
        out = {n: self.get_parameter(n).value for n in defaults}
        try:
            out['waypoints'] = list(self.get_parameter('waypoints').value)
        except ParameterUninitializedException:  # typed-only declaration, no override
            out['waypoints'] = []
        return out

    # --- helpers -----------------------------------------------------------
    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _world_pose(self) -> Optional[tuple[Vec3, float]]:
        local = self._vehicle.local_position()
        yaw = self._vehicle.yaw()
        if local is None or yaw is None:
            return None
        return local_to_world(local, self._origin), yaw

    def _on_agent_state(self, msg: AgentState) -> None:
        try:
            airborne = FlightState(msg.flight_state) in (
                FlightState.HOVER, FlightState.MISSION)
        except ValueError:
            airborne = False
        self._leader_tracker.update(
            msg.agent_id, tuple(msg.position_ned), msg.yaw, self._now_s(), airborne)

    # --- commands ----------------------------------------------------------
    def _on_command(self, msg: SwarmCommand) -> None:
        if msg.target_id not in (0, self._agent_id):
            return
        now_s = self._now_s()
        if msg.command == CMD_TAKEOFF:
            pose = self._world_pose()
            if pose is None:
                self.get_logger().warn('TAKEOFF ignored: no local position yet')
                return
            world, yaw = pose
            prev = self._fsm.state
            self._fsm.on_command(
                msg.command, now_s, msg.altitude if msg.altitude > 0 else None)
            if should_capture_takeoff(prev, self._fsm.state):
                self._takeoff_xy_yaw = (world[0], world[1], yaw)
                self._hold_pos = world
        else:
            self._fsm.on_command(msg.command, now_s)

    # --- control loop ------------------------------------------------------
    def _control_step(self) -> None:
        snap = self._vehicle.snapshot()
        pose = self._world_pose()
        if snap is None or pose is None:
            return
        actions = self._fsm.step(snap, self._now_s())
        if actions.request_offboard:
            self._vehicle.set_offboard()
        if actions.request_arm:
            self._vehicle.arm()
        if actions.request_land:
            self._vehicle.land()

        world, yaw = pose
        state = self._fsm.state
        if state != self._last_state:
            self.get_logger().info(f'{self._last_state.name} -> {state.name}')
            if state == FlightState.HOVER:
                self._hold_pos = world
            if state == FlightState.MISSION and self._waypoints is not None:
                self._waypoints.reset()  # every mission starts at the first waypoint
                self._carrot.reset(world)
            self._last_state = state

        if state == FlightState.LANDING:
            # PX4 is in its own Land mode; an ongoing offboard stream keeps the
            # land detector from reporting landed in SITL, so go silent.
            return

        now_s = self._now_s()
        airborne = state in _AIRBORNE_STATES and self._takeoff_xy_yaw is not None
        hold_pos = self._hold_pos if airborne and self._hold_pos is not None else world
        mission_target = None
        if self._is_leader and state == FlightState.MISSION and self._waypoints is not None:
            goal = self._waypoints.target(world)  # switching uses the actual position
            mission_target = self._carrot.update(goal, now_s)

        leader = self._leader_tracker.latest()
        args = (state, self._is_leader, hold_pos, self._fsm.takeoff_alt_m, leader, now_s,
                self._leader_timeout_s, mission_target, self._offset_frd,
                self._rotate_with_leader)
        target, leader_ok = compute_target(*args)
        if not self._is_leader:
            event = self._loss_monitor.step(
                state in (FlightState.HOVER, FlightState.MISSION), leader_ok)
            if event == 'stale':
                self.get_logger().warn('leader stale, holding')
                self._hold_pos = world
                target = world
            elif event == 'regained':
                self.get_logger().info('leader regained')

        target_yaw = self._takeoff_xy_yaw[2] if airborne else yaw
        self._vehicle.send_setpoint(world_to_local(target, self._origin), target_yaw)
        self._fsm.note_setpoint_sent()

    # --- telemetry ---------------------------------------------------------
    def _publish_state(self) -> None:
        pose = self._world_pose()
        vel = self._vehicle.velocity()
        if pose is None or vel is None:
            return
        snap = self._vehicle.snapshot()
        msg = AgentState()
        msg.stamp = self.get_clock().now().to_msg()
        msg.seq = self._seq
        msg.agent_id = self._agent_id
        msg.role = self._role
        msg.leader_id = self._leader_id
        msg.flight_state = int(self._fsm.state)
        msg.armed = bool(snap.armed) if snap is not None else False
        msg.position_ned = [float(v) for v in pose[0]]
        msg.velocity_ned = [float(v) for v in vel]
        msg.yaw = float(pose[1])
        msg.battery_remaining = float(self._vehicle.battery())
        self._state_pub.publish(msg)
        self._seq += 1


def main(args=None) -> int:
    rclpy.init(args=args)
    node = None
    try:
        try:
            node = DroneAgent(_bootstrap_agent_id(args))
        except ValueError as e:
            print(f'drone_agent: configuration error: {e}', file=sys.stderr)
            return 2
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        return 0
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
