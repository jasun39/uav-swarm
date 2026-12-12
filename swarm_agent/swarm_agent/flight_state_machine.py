"""Pure-Python flight state machine (no ROS imports).

The ROS node calls ``step()`` at a fixed rate and converts the returned
``Actions`` into PX4 VehicleCommands.
"""
from dataclasses import dataclass
from enum import IntEnum
from typing import Optional

# Copied from SwarmCommand.CMD_* (no ROS import here).
CMD_TAKEOFF = 1
CMD_START_MISSION = 2
CMD_HOLD = 3
CMD_LAND = 4


class FlightState(IntEnum):
    IDLE = 0
    ARMING = 1
    TAKING_OFF = 2
    HOVER = 3
    MISSION = 4
    LANDING = 5
    LANDED = 6
    ERROR = 7


@dataclass
class VehicleSnapshot:
    armed: bool
    offboard: bool
    altitude_m: float  # positive up
    landed: bool


@dataclass
class Actions:
    request_offboard: bool = False
    request_arm: bool = False
    request_land: bool = False


class FlightStateMachine:
    def __init__(
        self,
        takeoff_alt_m: float,
        warmup_setpoints: int = 10,
        arm_timeout_s: float = 5.0,
        arm_retry_s: float = 1.0,
        alt_tolerance_m: float = 0.3,
    ):
        self._takeoff_alt_m = takeoff_alt_m
        self._warmup = warmup_setpoints
        self._arm_timeout_s = arm_timeout_s
        self._arm_retry_s = arm_retry_s
        self._alt_tol = alt_tolerance_m
        self.state = FlightState.IDLE
        self._setpoints = 0
        self._arming_start: Optional[float] = None
        self._last_request: Optional[float] = None
        self._land_pending = False

    @property
    def takeoff_alt_m(self) -> float:
        return self._takeoff_alt_m

    def note_setpoint_sent(self) -> None:
        self._setpoints += 1

    def on_command(self, command: int, now_s: float, altitude: Optional[float] = None) -> None:
        s = self.state
        if command == CMD_TAKEOFF:
            if s in (FlightState.IDLE, FlightState.LANDED, FlightState.ERROR):
                if altitude is not None and altitude > 0:
                    self._takeoff_alt_m = altitude
                self.state = FlightState.ARMING
                self._setpoints = 0  # fresh warmup for every arming attempt
                self._arming_start = now_s
                self._last_request = None
        elif command == CMD_START_MISSION:
            if s == FlightState.HOVER:
                self.state = FlightState.MISSION
        elif command == CMD_HOLD:
            if s in (FlightState.MISSION, FlightState.HOVER):
                self.state = FlightState.HOVER
        elif command == CMD_LAND:
            if s in (FlightState.TAKING_OFF, FlightState.HOVER, FlightState.MISSION):
                self.state = FlightState.LANDING
                self._land_pending = True

    def step(self, snap: VehicleSnapshot, now_s: float) -> Actions:
        actions = Actions()
        s = self.state
        if s == FlightState.ARMING:
            if snap.armed and snap.offboard:
                self.state = FlightState.TAKING_OFF
            elif now_s - self._arming_start > self._arm_timeout_s:
                self.state = FlightState.ERROR
            elif self._setpoints >= self._warmup and (
                self._last_request is None
                or now_s - self._last_request >= self._arm_retry_s
            ):
                actions.request_offboard = True
                actions.request_arm = True
                self._last_request = now_s
        elif s == FlightState.TAKING_OFF:
            if abs(snap.altitude_m - self._takeoff_alt_m) <= self._alt_tol:
                self.state = FlightState.HOVER
        elif s == FlightState.LANDING:
            if self._land_pending:
                actions.request_land = True
                self._land_pending = False
            if snap.landed and not snap.armed:
                self.state = FlightState.LANDED
        return actions
