import csv
import math
from types import SimpleNamespace

import pytest

from swarm_agent.csv_log import (CSV_HEADER, FORMATION_HEADER, CsvLogger,
                                 formation_targets, state_row)


def test_state_row_order():
    m = SimpleNamespace(agent_id=2, role=0, leader_id=1, flight_state=4, position_ned=[1, 2, -5],
                        velocity_ned=[0, 0, 0], yaw=0.1, battery_remaining=0.9, seq=7)
    assert state_row(1.5, m) == [1.5, 2, 0, 1, 4, 1, 2, -5, 0, 0, 0, 0.1, 0.9, 7]


def test_formation_targets_followers_only():
    st = {i: SimpleNamespace(position_ned=[0, 0, -5], yaw=0.0) for i in (1, 2, 3)}
    t = formation_targets(st, 1, "column", 2.0, True)
    assert set(t) == {2, 3} and t[2] == pytest.approx((-2.0, 0.0, -5.0))


def test_formation_targets_missing_leader():
    st = {i: SimpleNamespace(position_ned=[0, 0, -5], yaw=0.0) for i in (2, 3)}
    assert formation_targets(st, 1, "column", 2.0, True) == {}


def test_formation_targets_rotated():
    st = {i: SimpleNamespace(position_ned=[10, 5, -5], yaw=math.pi / 2) for i in (1, 2)}
    t = formation_targets(st, 1, "column", 2.0, True)
    # leader heading east: 2 m behind -> 2 m west of the leader
    assert t[2] == pytest.approx((10.0, 3.0, -5.0), abs=1e-9)
    t = formation_targets(st, 1, "column", 2.0, False)
    assert t[2] == pytest.approx((8.0, 5.0, -5.0), abs=1e-9)


def test_csv_logger_writes_files(tmp_path):
    log_dir = tmp_path / "logs"
    with CsvLogger(str(log_dir), "20260101-120000") as lg:
        lg.write_state([1.0, 2, 0, 1, 4, 0, 0, -5, 0, 0, 0, 0.0, 1.0, 3])
        lg.write_formation([1.0, 1, 2, 0.1, 0.2])
        assert lg.states_path == str(log_dir / "20260101-120000_states.csv")
        assert lg.formation_path == str(log_dir / "20260101-120000_formation.csv")
        # flushed after each row, readable while still open
        with open(lg.states_path) as f:
            assert len(list(csv.reader(f))) == 2
    with open(log_dir / "20260101-120000_states.csv") as f:
        rows = list(csv.reader(f))
    assert rows[0] == CSV_HEADER and rows[1][1] == "2" and rows[1][-1] == "3"
    with open(log_dir / "20260101-120000_formation.csv") as f:
        rows = list(csv.reader(f))
    assert rows[0] == FORMATION_HEADER and rows[1][2] == "2"
