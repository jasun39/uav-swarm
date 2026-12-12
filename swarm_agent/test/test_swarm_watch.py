from types import SimpleNamespace

from swarm_agent.swarm_watch_node import format_swarm, state_name


def _msg(agent_id, role, state, armed, z):
    return SimpleNamespace(agent_id=agent_id, role=role, flight_state=state,
                           armed=armed, position_ned=[0.0, 0.0, z])


def test_state_name_known_and_unknown():
    assert state_name(3) == "HOVER"
    assert state_name(42) == "?42"


def test_format_swarm_sorted_with_roles_and_altitude():
    latest = {
        2: (_msg(2, 0, 0, False, 0.0), 10.0),
        1: (_msg(1, 1, 3, True, -5.0), 10.0),
    }
    line = format_swarm(latest, now_s=10.5, stale_after_s=1.0)
    assert line == "1L HOVER      ARM alt=  5.0 | 2F IDLE       dis alt=  0.0"


def test_format_swarm_marks_stale_agent():
    latest = {1: (_msg(1, 1, 3, True, -5.0), 7.0)}
    assert format_swarm(latest, now_s=10.0, stale_after_s=1.0).endswith("STALE 3.0s")


def test_format_swarm_empty():
    assert format_swarm({}, now_s=0.0, stale_after_s=1.0) == "no AgentState received yet"
