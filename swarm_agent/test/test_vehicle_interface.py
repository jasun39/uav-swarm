import math
import os

import pytest
import rclpy
from px4_msgs.msg import VehicleCommand
from rclpy.qos import DurabilityPolicy, HistoryPolicy, ReliabilityPolicy

from swarm_agent.vehicle_interface import (
    VehicleInterface,
    load_px4_topics,
    make_offboard_mode,
    make_position_setpoint,
    make_vehicle_command,
    px4_namespace,
    px4_qos,
    target_system,
)

REQUIRED_KEYS = [
    'vehicle_local_position', 'vehicle_status', 'vehicle_land_detected',
    'battery_status', 'offboard_control_mode', 'trajectory_setpoint',
    'vehicle_command',
]
SHIPPED_YAML = os.path.join(
    os.path.dirname(__file__), '..', 'config', 'px4_topics.yaml')


def test_namespace_and_sysid():
    assert px4_namespace(1) == '/px4_1' and px4_namespace(0) == '' and target_system(3) == 4


def test_position_setpoint_nan_fields():
    sp = make_position_setpoint((1.0, 2.0, -5.0), 0.5, 123)
    assert list(sp.position) == pytest.approx([1.0, 2.0, -5.0])
    assert sp.yaw == pytest.approx(0.5)
    assert all(math.isnan(v) for v in
               list(sp.velocity) + list(sp.acceleration) + list(sp.jerk))
    assert math.isnan(sp.yawspeed)
    assert sp.timestamp == 123


def test_offboard_mode_position_only():
    m = make_offboard_mode(1)
    assert m.position
    assert not (m.velocity or m.acceleration or m.attitude or m.body_rate)
    assert m.timestamp == 1


def test_vehicle_command_target():
    c = make_vehicle_command(
        VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 3, 10, 1.0)
    assert c.target_system == 3 and c.param1 == 1.0 and c.from_external
    assert c.target_component == 1 and c.source_system == 1
    assert c.source_component == 1 and c.timestamp == 10


def test_qos_best_effort():
    q = px4_qos()
    assert q.reliability == ReliabilityPolicy.BEST_EFFORT
    assert q.durability == DurabilityPolicy.TRANSIENT_LOCAL
    assert q.history == HistoryPolicy.KEEP_LAST and q.depth == 1


def test_load_topics_valid(tmp_path):
    p = tmp_path / 't.yaml'
    p.write_text(''.join(f'{k}: /fmu/{k}\n' for k in REQUIRED_KEYS))
    topics = load_px4_topics(str(p))
    assert topics['vehicle_status'] == '/fmu/vehicle_status'
    assert set(REQUIRED_KEYS) <= set(topics)


def test_load_topics_missing_key(tmp_path):
    p = tmp_path / 't.yaml'
    p.write_text(''.join(f'{k}: /fmu/{k}\n' for k in REQUIRED_KEYS[1:]))
    with pytest.raises(ValueError, match='vehicle_local_position'):
        load_px4_topics(str(p))


def test_shipped_yaml_has_all_keys():
    topics = load_px4_topics(SHIPPED_YAML)
    assert all(k in topics for k in REQUIRED_KEYS)


@pytest.fixture
def ros_node():
    rclpy.init()
    node = rclpy.create_node('test_vehicle_interface')
    yield node
    node.destroy_node()
    rclpy.shutdown()


def test_interface_topics_and_empty_state(ros_node):
    topics = load_px4_topics(SHIPPED_YAML)
    vi = VehicleInterface(ros_node, 2, topics)
    pubs = {i.topic_name for i in ros_node.publishers
            if i.topic_name.startswith('/px4_2')}
    subs = {i.topic_name for i in ros_node.subscriptions
            if i.topic_name.startswith('/px4_2')}
    assert pubs == {
        '/px4_2' + topics['offboard_control_mode'],
        '/px4_2' + topics['trajectory_setpoint'],
        '/px4_2' + topics['vehicle_command'],
    }
    assert subs == {
        '/px4_2' + topics[k] for k in
        ('vehicle_local_position', 'vehicle_status',
         'vehicle_land_detected', 'battery_status')
    }
    assert vi.snapshot() is None
    assert vi.battery() == -1.0
    assert vi.local_position() is None
    assert vi.velocity() is None and vi.yaw() is None
