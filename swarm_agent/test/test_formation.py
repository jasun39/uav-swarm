import itertools
import math

import pytest

from swarm_agent.formation import (
    follower_setpoint,
    formation_error,
    formation_offsets,
    slot_index,
)
from swarm_agent.frames import enu_spawn_to_ned_origin, local_to_world, world_to_local


def test_leader_slot_is_origin():
    assert formation_offsets("v", 5, 2.0)[0] == (0.0, 0.0, 0.0)


@pytest.mark.parametrize("shape", ["line", "column", "v", "ring"])
def test_offsets_min_distance(shape):
    offs = formation_offsets(shape, 8, 2.0)
    assert len(offs) == 8
    assert min(math.dist(a, b) for a, b in itertools.combinations(offs, 2)) >= 2.0 - 1e-9


def test_unknown_shape_raises():
    with pytest.raises(ValueError):
        formation_offsets("circle", 3, 2.0)


def test_invalid_n_raises():
    with pytest.raises(ValueError):
        formation_offsets("line", 0, 2.0)


def test_exact_offsets():
    assert formation_offsets("column", 3, 2.0) == [(0.0, 0.0, 0.0), (-2.0, 0.0, 0.0), (-4.0, 0.0, 0.0)]
    assert formation_offsets("line", 4, 2.0) == [
        (0.0, 0.0, 0.0), (0.0, 2.0, 0.0), (0.0, -2.0, 0.0), (0.0, 4.0, 0.0)]
    assert formation_offsets("v", 3, 2.0) == [(0.0, 0.0, 0.0), (-2.0, 2.0, 0.0), (-2.0, -2.0, 0.0)]


def test_ring_radius_equal_for_all_followers():
    for off in formation_offsets("ring", 3, 2.0)[1:]:
        assert math.hypot(off[0], off[1]) == pytest.approx(2.0)
    expected = 2.0 / (2.0 * math.sin(math.pi / 7))
    for off in formation_offsets("ring", 8, 2.0)[1:]:
        assert math.hypot(off[0], off[1]) == pytest.approx(expected)
        assert off[2] == 0.0


@pytest.mark.parametrize("n", [4, 5])
def test_ring_mirror_symmetric(n):
    offs = formation_offsets("ring", n, 2.0)
    for f, r, d in offs:
        assert any(pytest.approx((f, -r, d)) == o for o in offs)


def test_ring_layout_examples():
    o3 = formation_offsets("ring", 3, 2.0)
    assert o3[0] == (0.0, 0.0, 0.0)
    assert o3[1] == pytest.approx((0.0, 2.0, 0.0))
    assert o3[2] == pytest.approx((0.0, -2.0, 0.0))
    assert formation_offsets("ring", 4, 2.0)[1] == pytest.approx((-2.0, 0.0, 0.0), abs=1e-9)
    assert formation_offsets("ring", 2, 2.0)[1] == pytest.approx((-2.0, 0.0, 0.0))
    assert formation_offsets("ring", 1, 2.0) == [(0.0, 0.0, 0.0)]


def test_slot_index():
    assert slot_index(3, [1, 2, 3, 4], leader_id=2) == 2
    assert slot_index(2, [1, 2, 3, 4], leader_id=2) == 0


def test_slot_index_unknown_agent_raises():
    with pytest.raises(ValueError):
        slot_index(9, [1, 2, 3], leader_id=1)


def test_follower_setpoint_rotates_with_leader():
    p = follower_setpoint((0, 0, -5), math.pi / 2, (-2.0, 0.0, 0.0), rotate_with_leader=True)
    assert p == pytest.approx((0.0, -2.0, -5.0))   # leader facing east -> "behind" is west


def test_follower_setpoint_fixed_heading():
    assert follower_setpoint((0, 0, -5), math.pi / 2, (-2.0, 0.0, 0.0), False) == pytest.approx((-2.0, 0.0, -5.0))


def test_follower_local_setpoint_two_origins():
    leader_world = local_to_world((0.0, 0.0, -5.0), enu_spawn_to_ned_origin(0.0, 0.0))
    target_world = follower_setpoint(leader_world, 0.0, (-2.0, 0.0, 0.0), False)
    follower_origin = enu_spawn_to_ned_origin(0.0, 2.0)          # spawned 2 m north
    assert world_to_local(target_world, follower_origin) == pytest.approx((-4.0, 0.0, -5.0))


def test_formation_error():
    rms, mx = formation_error({2: (1, 0, 0), 3: (0, 0, 0)}, {2: (0, 0, 0), 3: (0, 0, 0)})
    assert rms == pytest.approx(math.sqrt(0.5)) and mx == pytest.approx(1.0)


def test_formation_error_no_common_keys():
    assert formation_error({1: (0, 0, 0)}, {2: (0, 0, 0)}) == (0.0, 0.0)
