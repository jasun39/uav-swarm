import pytest

from swarm_agent.agent_logic import LeaderInfo, LeaderTracker, compute_target
from swarm_agent.flight_state_machine import FlightState

HOLD = (0, 3, -5)
OFF = (-3.0, 3.0, 0.0)
MT = (7.0, 7.0, -5.0)


def test_own_state_ignored():
    lt = LeaderTracker(own_id=2, leader_id=1)
    lt.update(2, (9, 9, -5), 0.0, 1.0)
    assert lt.latest() is None
    lt.update(3, (9, 9, -5), 0.0, 1.0)
    assert lt.latest() is None
    lt.update(1, (1, 0, -5), 0.0, 1.0)
    assert lt.latest().position_ned == (1, 0, -5)


def test_leader_never_tracks_itself():
    lt = LeaderTracker(own_id=1, leader_id=1)
    lt.update(1, (1, 0, -5), 0.0, 1.0)
    assert lt.latest() is None


def test_follower_follows_fresh_leader():
    leader = LeaderInfo(1, (10.0, 0.0, -5.0), 0.0, 9.9)
    tgt, ok = compute_target(FlightState.MISSION, False, HOLD, 5.0, leader, 10.0, 1.0,
                             None, OFF, True)
    assert ok and tgt == pytest.approx((7.0, 3.0, -5.0))


def test_follower_follows_fresh_leader_in_hover():
    leader = LeaderInfo(1, (10.0, 0.0, -5.0), 0.0, 9.9)
    tgt, ok = compute_target(FlightState.HOVER, False, HOLD, 5.0, leader, 10.0, 1.0,
                             None, OFF, True)
    assert ok and tgt == pytest.approx((7.0, 3.0, -5.0))


def test_stale_leader_holds_position():
    leader = LeaderInfo(1, (10.0, 0.0, -5.0), 0.0, 8.0)
    tgt, ok = compute_target(FlightState.MISSION, False, HOLD, 5.0, leader, 10.0, 1.0,
                             None, OFF, True)
    assert not ok and tgt == (0, 3, -5)


def test_no_leader_yet_holds_position():
    tgt, ok = compute_target(FlightState.HOVER, False, HOLD, 5.0, None, 0.0, 1.0,
                             None, OFF, True)
    assert not ok and tgt == (0, 3, -5)


def test_leader_mission_and_hover():
    tgt, ok = compute_target(FlightState.MISSION, True, HOLD, 5.0, None, 0.0, 1.0,
                             MT, (0.0, 0.0, 0.0), True)
    assert ok and tgt == MT
    tgt, ok = compute_target(FlightState.MISSION, True, HOLD, 5.0, None, 0.0, 1.0,
                             None, (0.0, 0.0, 0.0), True)
    assert ok and tgt == HOLD
    tgt, ok = compute_target(FlightState.HOVER, True, HOLD, 5.0, None, 0.0, 1.0,
                             MT, (0.0, 0.0, 0.0), True)
    assert ok and tgt == HOLD


def test_takeoff_states_hold_xy_at_takeoff_alt():
    for role in (True, False):
        for st in (FlightState.ARMING, FlightState.TAKING_OFF):
            tgt, _ = compute_target(st, role, (3.0, 4.0, -0.2), 5.0, None, 0.0, 1.0,
                                    MT, OFF, True)
            assert tgt == (3.0, 4.0, -5.0)


def test_idle_like_states_hold_pos():
    for role in (True, False):
        for st in (FlightState.IDLE, FlightState.LANDED, FlightState.ERROR,
                   FlightState.LANDING):
            leader = LeaderInfo(1, (10.0, 0.0, -5.0), 0.0, 9.9)
            tgt, _ = compute_target(st, role, HOLD, 5.0, leader, 10.0, 1.0, MT, OFF, True)
            assert tgt == HOLD


def test_leader_ok_reported_in_every_state():
    fresh = LeaderInfo(1, (10.0, 0.0, -5.0), 0.0, 9.9)
    for st in FlightState:
        _, ok = compute_target(st, True, HOLD, 5.0, None, 0.0, 1.0, MT, OFF, True)
        assert ok
        _, ok = compute_target(st, False, HOLD, 5.0, fresh, 10.0, 1.0, MT, OFF, True)
        assert ok
        _, ok = compute_target(st, False, HOLD, 5.0, None, 10.0, 1.0, MT, OFF, True)
        assert not ok


def test_not_airborne_leader_is_not_followed():
    leader = LeaderInfo(1, (10.0, 0.0, -0.1), 0.0, 9.9, False)
    for st in (FlightState.HOVER, FlightState.MISSION):
        tgt, ok = compute_target(st, False, HOLD, 5.0, leader, 10.0, 1.0, None, OFF, True)
        assert not ok and tgt == HOLD


def test_leader_tracker_stores_airborne():
    lt = LeaderTracker(own_id=2, leader_id=1)
    lt.update(1, (1, 0, -5), 0.0, 1.0)
    assert lt.latest().airborne is True
    lt.update(1, (1, 0, -5), 0.0, 1.0, airborne=False)
    assert lt.latest().airborne is False


def test_loss_monitor_events():
    from swarm_agent.agent_logic import LeaderLossMonitor
    m = LeaderLossMonitor()
    assert m.step(False, False) is None          # on the ground: silent
    assert m.step(True, True) is None            # enter HOVER with usable leader
    assert m.step(True, True) is None
    assert m.step(True, False) == 'stale'        # real loss
    assert m.step(True, False) is None           # once only
    assert m.step(True, True) == 'regained'
    assert m.step(False, True) is None           # leave follow states
    assert m.step(True, True) is None            # re-entry: no log
    assert m.step(False, False) is None
    assert m.step(True, False) == 'stale'        # enter without usable leader
    assert m.step(True, False) is None
