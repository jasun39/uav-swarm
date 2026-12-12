from swarm_agent.drone_agent_node import compute_target
from swarm_agent.flight_state_machine import FlightState

CAP = (3.0, 4.0, 0.7)
CUR = (10.0, 20.0, -1.0)


def test_takeoff_states_hold_captured_xy_at_alt():
    for st in (FlightState.ARMING, FlightState.TAKING_OFF, FlightState.HOVER,
               FlightState.MISSION):
        assert compute_target(st, CAP, 5.0, CUR, 0.1) == ((3.0, 4.0, -5.0), 0.7)


def test_idle_like_states_follow_current_pose():
    for st in (FlightState.IDLE, FlightState.LANDED, FlightState.ERROR,
               FlightState.LANDING):
        assert compute_target(st, CAP, 5.0, CUR, 0.1) == (CUR, 0.1)


def test_no_capture_falls_back_to_current():
    assert compute_target(FlightState.HOVER, None, 5.0, CUR, 0.1) == (CUR, 0.1)


def test_should_capture_only_on_entering_arming():
    from swarm_agent.drone_agent_node import should_capture_takeoff as f
    assert f(FlightState.IDLE, FlightState.ARMING)
    assert f(FlightState.LANDED, FlightState.ARMING)
    assert f(FlightState.ERROR, FlightState.ARMING)
    assert not f(FlightState.ARMING, FlightState.ARMING)
    assert not f(FlightState.HOVER, FlightState.HOVER)
