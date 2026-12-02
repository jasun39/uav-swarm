import math

import pytest

from swarm_agent.frames import (
    enu_spawn_to_ned_origin,
    local_to_world,
    ned_to_enu,
    world_to_local,
    wrap_angle,
)


def test_enu_spawn_to_ned_origin():
    assert enu_spawn_to_ned_origin(3.0, 2.0) == (2.0, 3.0, 0.0)


def test_local_world_roundtrip():
    o = (2.0, 0.0, 0.0)
    assert world_to_local(local_to_world((1.0, 1.0, -5.0), o), o) == pytest.approx((1.0, 1.0, -5.0))


def test_local_to_world_adds_origin():
    assert local_to_world((1.0, 1.0, -5.0), (2.0, 3.0, 0.0)) == (3.0, 4.0, -5.0)


def test_ned_to_enu():
    assert ned_to_enu((1.0, 2.0, -3.0)) == (2.0, 1.0, 3.0)


def test_wrap_angle():
    assert wrap_angle(3 * math.pi) == pytest.approx(math.pi)
    assert wrap_angle(-math.pi / 2 - 2 * math.pi) == pytest.approx(-math.pi / 2)


def test_wrap_angle_boundary_is_half_open():
    assert wrap_angle(-math.pi) == pytest.approx(math.pi)
    assert wrap_angle(math.pi) == pytest.approx(math.pi)
    assert wrap_angle(0.0) == 0.0
    for a in (-7.0, -3.2, 3.2, 10.0):
        w = wrap_angle(a)
        assert -math.pi < w <= math.pi


@pytest.mark.parametrize("v", [(1.0, 2.0, 3.0), (-4.5, 0.0, -7.25), (0.0, 0.0, 0.0)])
def test_ned_enu_roundtrip(v):
    # NED -> ENU -> NED gives the same point
    assert ned_to_enu(ned_to_enu(v)) == pytest.approx(v)


def test_ned_to_enu_axes():
    # north->y, east->x, down->-z
    assert ned_to_enu((1.0, 2.0, -3.0)) == pytest.approx((2.0, 1.0, 3.0))


def test_spawn_origin_back_to_enu():
    assert ned_to_enu(enu_spawn_to_ned_origin(3.0, 2.0)) == pytest.approx((3.0, 2.0, 0.0))
