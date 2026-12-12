from swarm_agent.flight_state_machine import FlightState


def test_should_capture_only_on_entering_arming():
    from swarm_agent.drone_agent_node import should_capture_takeoff as f
    assert f(FlightState.IDLE, FlightState.ARMING)
    assert f(FlightState.LANDED, FlightState.ARMING)
    assert f(FlightState.ERROR, FlightState.ARMING)
    assert not f(FlightState.ARMING, FlightState.ARMING)
    assert not f(FlightState.HOVER, FlightState.HOVER)
