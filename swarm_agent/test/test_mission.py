import pytest

from swarm_agent.mission import (
    SpeedLimitedTarget, WaypointTracker, step_toward, waypoints_from_flat)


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


def test_step_toward_partial_step_length():
    out = step_toward((0, 0, 0), (3, 4, 0), 2.5)
    assert out == pytest.approx((1.5, 2.0, 0.0))


def test_step_toward_overshoot_returns_goal_exactly():
    assert step_toward((0, 0, 0), (1, 0, 0), 5.0) == (1.0, 0.0, 0.0)
    assert step_toward((0, 0, 0), (1, 0, 0), 1.0) == (1.0, 0.0, 0.0)


def test_step_toward_zero_distance_and_zero_step():
    assert step_toward((2, 2, -5), (2, 2, -5), 1.0) == (2.0, 2.0, -5.0)
    assert step_toward((0, 0, 0), (1, 0, 0), 0.0) == (0.0, 0.0, 0.0)


def test_step_toward_negative_step_raises():
    with pytest.raises(ValueError):
        step_toward((0, 0, 0), (1, 0, 0), -0.1)


def test_speed_limited_first_update_returns_start():
    c = SpeedLimitedTarget(2.0)
    c.reset((1, 2, -5))
    assert c.update((10, 2, -5), 100.0) == (1.0, 2.0, -5.0)


def test_speed_limited_respects_speed():
    c = SpeedLimitedTarget(2.0)
    c.reset((0, 0, -5))
    c.update((10, 0, -5), 0.0)
    out = (0, 0, -5)
    for i in range(1, 11):  # 10 x 0.1 s
        out = c.update((10, 0, -5), 0.1 * i)
    assert out == pytest.approx((2.0, 0.0, -5.0))


def test_speed_limited_reaches_goal_exactly():
    c = SpeedLimitedTarget(2.0)
    c.reset((0, 0, 0))
    c.update((0.3, 0, 0), 0.0)
    assert c.update((0.3, 0, 0), 0.15) == (0.3, 0.0, 0.0)


def test_speed_limited_dt_clamped():
    c = SpeedLimitedTarget(2.0, max_dt_s=0.2)
    c.reset((0, 0, 0))
    c.update((100, 0, 0), 0.0)
    assert c.update((100, 0, 0), 50.0) == pytest.approx((0.4, 0.0, 0.0))
    # time going backwards gives no movement
    assert c.update((100, 0, 0), 10.0) == pytest.approx((0.4, 0.0, 0.0))


def test_speed_limited_reset_restarts_from_new_start():
    c = SpeedLimitedTarget(2.0)
    c.reset((0, 0, 0))
    c.update((10, 0, 0), 0.0)
    c.update((10, 0, 0), 0.1)
    c.reset((5, 5, -5))
    assert c.update((10, 0, 0), 7.0) == (5.0, 5.0, -5.0)
    assert c.update((10, 5, -5), 7.1) == pytest.approx((5.2, 5.0, -5.0))


def test_speed_limited_rejects_non_positive_speed():
    with pytest.raises(ValueError):
        SpeedLimitedTarget(0.0)
