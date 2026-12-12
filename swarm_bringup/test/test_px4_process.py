import itertools
import math

import pytest

from swarm_bringup.px4_process import (
    agent_spawn_params,
    px4_cmd,
    px4_env,
    spawn_positions_enu,
)


def test_spawn_positions_unique_and_spaced():
    p = spawn_positions_enu(5, 3.0)
    assert p[0] == (0.0, 0.0) and len(set(p)) == 5
    assert min(math.dist(a, b) for a, b in itertools.combinations(p, 2)) == pytest.approx(3.0)


def test_px4_env():
    base = {"PATH": "/usr/bin"}
    e = px4_env(2, (3.0, 0.0), base, headless=True)
    assert e["PX4_GZ_MODEL_POSE"] == "3.0,0.0" and e["PX4_SYS_AUTOSTART"] == "4001"
    assert e["HEADLESS"] == "1" and e["PATH"] == "/usr/bin" and "HEADLESS" not in base


def test_px4_env_not_headless():
    e = px4_env(1, (0.0, 0.0), {"PATH": "/usr/bin"})
    assert "HEADLESS" not in e


def test_px4_cmd():
    cmd = px4_cmd("/home/u/PX4-Autopilot", 3)
    assert cmd[-2:] == ["-i", "3"]
    assert "-d" in cmd


def test_agent_and_px4_share_spawn():
    pos = spawn_positions_enu(3, 3.0)
    assert agent_spawn_params(2, pos) == {"spawn_x_enu": 3.0, "spawn_y_enu": 0.0}
