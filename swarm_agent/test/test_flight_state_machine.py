from swarm_agent.flight_state_machine import (
    CMD_HOLD,
    CMD_LAND,
    CMD_START_MISSION,
    CMD_TAKEOFF,
    FlightState,
    FlightStateMachine,
    VehicleSnapshot,
)


def snap(armed=False, offboard=False, alt=0.0, landed=True):
    return VehicleSnapshot(armed, offboard, alt, landed)


def _warm():
    fsm = FlightStateMachine(5.0)
    fsm.on_command(CMD_TAKEOFF, 0.0)
    for _ in range(10):
        fsm.note_setpoint_sent()
    return fsm


def _hovering():
    fsm = _warm()
    fsm.step(snap(), 0.0)
    fsm.step(snap(True, True, 0.5, False), 1.0)
    assert fsm.state == FlightState.TAKING_OFF
    fsm.step(snap(True, True, 4.8, False), 5.0)
    assert fsm.state == FlightState.HOVER
    return fsm


def test_takeoff_waits_for_warmup():
    fsm = FlightStateMachine(5.0)
    fsm.on_command(1, 0.0)
    for _ in range(9):
        fsm.note_setpoint_sent()
    assert not fsm.step(snap(), 0.1).request_arm
    fsm.note_setpoint_sent()
    a = fsm.step(snap(), 0.2)
    assert a.request_arm and a.request_offboard and fsm.state == FlightState.ARMING


def test_arm_rate_limited():
    fsm = _warm()
    fsm.step(snap(), 0.0)
    assert not fsm.step(snap(), 0.5).request_arm
    assert fsm.step(snap(), 1.0).request_arm


def test_arming_timeout_goes_error():
    fsm = _warm()
    fsm.step(snap(), 0.0)
    fsm.step(snap(), 5.1)
    assert fsm.state == FlightState.ERROR and not fsm.step(snap(), 6.5).request_arm


def test_reaches_hover():
    fsm = _warm()
    fsm.step(snap(), 0.0)
    fsm.step(snap(True, True, 0.5, False), 1.0)
    assert fsm.state == FlightState.TAKING_OFF
    fsm.step(snap(True, True, 4.8, False), 5.0)
    assert fsm.state == FlightState.HOVER


def test_start_mission_ignored_when_idle():
    fsm = FlightStateMachine(5.0)
    fsm.on_command(2, 0.0)
    assert fsm.state == FlightState.IDLE


def test_land_then_landed():
    fsm = _hovering()
    fsm.on_command(4, 10.0)
    assert fsm.step(snap(True, True, 5.0, False), 10.0).request_land
    assert not fsm.step(snap(True, True, 3.0, False), 10.1).request_land
    fsm.step(snap(False, False, 0.0, True), 20.0)
    assert fsm.state == FlightState.LANDED


def test_error_takeoff_retries_arming():
    fsm = _warm()
    fsm.step(snap(), 0.0)
    fsm.step(snap(), 5.1)
    assert fsm.state == FlightState.ERROR
    fsm.on_command(CMD_TAKEOFF, 7.0)
    assert fsm.state == FlightState.ARMING
    for _ in range(10):  # warmup counter restarts on every ARMING entry
        fsm.note_setpoint_sent()
    assert fsm.step(snap(), 7.1).request_arm


def test_takeoff_after_landed_needs_fresh_warmup():
    fsm = _hovering()
    fsm.on_command(CMD_LAND, 10.0)
    fsm.step(snap(True, True, 5.0, False), 10.0)
    fsm.step(snap(False, False, 0.0, True), 20.0)
    assert fsm.state == FlightState.LANDED
    fsm.on_command(CMD_TAKEOFF, 21.0)
    assert fsm.state == FlightState.ARMING
    for _ in range(9):
        fsm.note_setpoint_sent()
    assert not fsm.step(snap(), 21.1).request_arm
    fsm.note_setpoint_sent()
    assert fsm.step(snap(), 21.2).request_arm


def test_hold_from_mission_goes_hover():
    fsm = _hovering()
    fsm.on_command(CMD_START_MISSION, 6.0)
    assert fsm.state == FlightState.MISSION
    fsm.on_command(CMD_HOLD, 7.0)
    assert fsm.state == FlightState.HOVER


def test_start_mission_from_hover():
    fsm = _hovering()
    fsm.on_command(CMD_START_MISSION, 6.0)
    assert fsm.state == FlightState.MISSION


def test_takeoff_altitude_override():
    fsm = FlightStateMachine(5.0)
    assert fsm.takeoff_alt_m == 5.0
    fsm.on_command(CMD_TAKEOFF, 0.0, 8.0)
    assert fsm.takeoff_alt_m == 8.0
    for _ in range(10):
        fsm.note_setpoint_sent()
    fsm.step(snap(), 0.0)
    fsm.step(snap(True, True, 0.5, False), 1.0)
    fsm.step(snap(True, True, 4.8, False), 2.0)
    assert fsm.state == FlightState.TAKING_OFF
    fsm.step(snap(True, True, 7.8, False), 3.0)
    assert fsm.state == FlightState.HOVER
