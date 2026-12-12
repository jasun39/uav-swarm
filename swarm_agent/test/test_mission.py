import pytest

from swarm_agent.mission import WaypointTracker, waypoints_from_flat


def test_tracker_advances_and_holds_last():
    t = WaypointTracker([(10, 0, -5), (10, 10, -5)], 0.5)
    assert t.target((0, 0, -5)) == (10, 0, -5)
    assert not t.done
    assert t.target((9.8, 0, -5)) == (10, 10, -5)
    assert not t.done
    assert t.target((10, 10, -5)) == (10, 10, -5) and t.done


def test_empty_waypoints_raises():
    with pytest.raises(ValueError):
        WaypointTracker([], 0.5)


def test_waypoints_from_flat():
    assert waypoints_from_flat([1, 2, 3, 4, 5, 6]) == [(1.0, 2.0, 3.0), (4.0, 5.0, 6.0)]
    assert waypoints_from_flat([]) == []


def test_waypoints_from_flat_bad_length():
    with pytest.raises(ValueError):
        waypoints_from_flat([1, 2, 3, 4])


def test_tracker_reset_restarts_route():
    t = WaypointTracker([(10, 0, -5), (10, 10, -5)], 0.5)
    t.target((10, 0, -5))
    t.target((10, 10, -5))
    assert t.done
    t.reset()
    assert not t.done
    assert t.target((0, 0, -5)) == (10, 0, -5)
