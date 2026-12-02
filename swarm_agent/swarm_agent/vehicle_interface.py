"""PX4 layer: topic wiring, message builders and a thin VehicleInterface.

Pure helpers are module-level so they can be tested without a running node.
All coordinates are PX4 local NED; altitude in VehicleSnapshot is positive up.
"""
import math
from typing import Optional, Sequence

import yaml
from px4_msgs.msg import (
    BatteryStatus,
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleLandDetected,
    VehicleLocalPosition,
    VehicleStatus,
)
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)

from swarm_agent.flight_state_machine import VehicleSnapshot

Vec3 = tuple[float, float, float]

REQUIRED_TOPIC_KEYS = (
    'vehicle_local_position',
    'vehicle_status',
    'vehicle_land_detected',
    'battery_status',
    'offboard_control_mode',
    'trajectory_setpoint',
    'vehicle_command',
)

LANDED_ALTITUDE_M = 0.2


def load_px4_topics(path: str) -> dict[str, str]:
    """Load the topic-name mapping; raise ValueError naming missing keys."""
    with open(path, 'r', encoding='utf-8') as f:
        data = yaml.safe_load(f)
    if not isinstance(data, dict):
        data = {}
    missing = [k for k in REQUIRED_TOPIC_KEYS if k not in data]
    if missing:
        raise ValueError(f'{path}: missing required topic keys: {", ".join(missing)}')
    return {str(k): str(v) for k, v in data.items()}


def px4_namespace(instance: int) -> str:
    return f'/px4_{instance}' if instance > 0 else ''


def target_system(instance: int) -> int:
    return instance + 1


def px4_qos() -> QoSProfile:
    return QoSProfile(
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
    )


def make_offboard_mode(timestamp_us: int) -> OffboardControlMode:
    msg = OffboardControlMode()
    msg.timestamp = int(timestamp_us)
    msg.position = True
    msg.velocity = False
    msg.acceleration = False
    msg.attitude = False
    msg.body_rate = False
    return msg


def make_position_setpoint(pos_ned: Sequence[float], yaw: float,
                           timestamp_us: int) -> TrajectorySetpoint:
    msg = TrajectorySetpoint()
    msg.timestamp = int(timestamp_us)
    msg.position = [float(v) for v in pos_ned]
    msg.velocity = [math.nan] * 3
    msg.acceleration = [math.nan] * 3
    msg.jerk = [math.nan] * 3
    msg.yaw = float(yaw)
    msg.yawspeed = math.nan
    return msg


def make_vehicle_command(command: int, target_sys: int, timestamp_us: int,
                         param1: float = 0.0, param2: float = 0.0) -> VehicleCommand:
    msg = VehicleCommand()
    msg.timestamp = int(timestamp_us)
    msg.command = int(command)
    msg.param1 = float(param1)
    msg.param2 = float(param2)
    msg.target_system = int(target_sys)
    msg.target_component = 1
    msg.source_system = 1
    msg.source_component = 1
    msg.from_external = True
    return msg


class VehicleInterface:
    """Publishes setpoints/commands to and caches telemetry from one PX4 instance."""

    def __init__(self, node: Node, instance: int, topics: dict[str, str]):
        self._node = node
        self._instance = instance
        ns = px4_namespace(instance)
        qos = px4_qos()

        self._local_pos: Optional[VehicleLocalPosition] = None
        self._status: Optional[VehicleStatus] = None
        self._land: Optional[VehicleLandDetected] = None
        self._battery: Optional[BatteryStatus] = None

        self._offboard_pub = node.create_publisher(
            OffboardControlMode, ns + topics['offboard_control_mode'], 10)
        self._setpoint_pub = node.create_publisher(
            TrajectorySetpoint, ns + topics['trajectory_setpoint'], 10)
        self._command_pub = node.create_publisher(
            VehicleCommand, ns + topics['vehicle_command'], 10)

        node.create_subscription(
            VehicleLocalPosition, ns + topics['vehicle_local_position'],
            self._on_local_pos, qos)
        node.create_subscription(
            VehicleStatus, ns + topics['vehicle_status'], self._on_status, qos)
        node.create_subscription(
            VehicleLandDetected, ns + topics['vehicle_land_detected'],
            self._on_land, qos)
        node.create_subscription(
            BatteryStatus, ns + topics['battery_status'], self._on_battery, qos)

    # --- callbacks -------------------------------------------------------
    def _on_local_pos(self, msg: VehicleLocalPosition) -> None:
        self._local_pos = msg

    def _on_status(self, msg: VehicleStatus) -> None:
        self._status = msg

    def _on_land(self, msg: VehicleLandDetected) -> None:
        self._land = msg

    def _on_battery(self, msg: BatteryStatus) -> None:
        self._battery = msg

    # --- helpers ---------------------------------------------------------
    def _now_us(self) -> int:
        return self._node.get_clock().now().nanoseconds // 1000

    def _send_command(self, command: int, param1: float = 0.0,
                      param2: float = 0.0) -> None:
        self._command_pub.publish(make_vehicle_command(
            command, target_system(self._instance), self._now_us(),
            param1, param2))

    # --- outgoing --------------------------------------------------------
    def send_setpoint(self, pos_ned_local: Vec3, yaw: float) -> None:
        ts = self._now_us()
        self._offboard_pub.publish(make_offboard_mode(ts))
        self._setpoint_pub.publish(make_position_setpoint(pos_ned_local, yaw, ts))

    def set_offboard(self) -> None:
        self._send_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)

    def arm(self) -> None:
        self._send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)

    def land(self) -> None:
        self._send_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)

    # --- incoming --------------------------------------------------------
    def snapshot(self) -> Optional[VehicleSnapshot]:
        if self._local_pos is None or self._status is None:
            return None
        armed = self._status.arming_state == VehicleStatus.ARMING_STATE_ARMED
        offboard = self._status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
        altitude_m = -float(self._local_pos.z)
        if self._land is not None:
            landed = bool(self._land.landed)
        else:
            landed = altitude_m < LANDED_ALTITUDE_M and not armed
        return VehicleSnapshot(armed=armed, offboard=offboard,
                               altitude_m=altitude_m, landed=landed)

    def local_position(self) -> Optional[Vec3]:
        p = self._local_pos
        return None if p is None else (float(p.x), float(p.y), float(p.z))

    def velocity(self) -> Optional[Vec3]:
        p = self._local_pos
        return None if p is None else (float(p.vx), float(p.vy), float(p.vz))

    def yaw(self) -> Optional[float]:
        p = self._local_pos
        return None if p is None else float(p.heading)

    def battery(self) -> float:
        return -1.0 if self._battery is None else float(self._battery.remaining)
