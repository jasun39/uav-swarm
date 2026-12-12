import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            OpaqueFunction, TimerAction)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from swarm_bringup.px4_process import (agent_spawn_params, px4_cmd, px4_env,
                                       spawn_positions_enu)


def _bool(name, value):
    v = str(value).strip().lower()
    if v not in ('true', 'false'):
        raise RuntimeError(f"{name} must be 'true' or 'false', got {value!r}")
    return v == 'true'


def _int(name, value):
    try:
        return int(value)
    except ValueError:
        raise RuntimeError(f"{name} must be an integer, got {value!r}") from None


def _launch_setup(context):
    cfg = {k: LaunchConfiguration(k).perform(context) for k in (
        'num_drones', 'spacing', 'formation_shape', 'leader_id', 'headless',
        'px4_dir', 'record_bag', 'log_dir')}
    n = _int('num_drones', cfg['num_drones'])
    leader_id = _int('leader_id', cfg['leader_id'])
    if n < 1:
        raise RuntimeError(f"num_drones must be >= 1, got {n}")
    if not 1 <= leader_id <= n:
        raise RuntimeError(f"leader_id must be in 1..{n}, got {leader_id}")
    try:
        spacing = float(cfg['spacing'])
    except ValueError:
        raise RuntimeError(f"spacing must be a number, got {cfg['spacing']!r}") from None
    headless = _bool('headless', cfg['headless'])
    record_bag = _bool('record_bag', cfg['record_bag'])
    px4_dir = os.path.expanduser(cfg['px4_dir'])

    positions = spawn_positions_enu(n, spacing)
    share = get_package_share_directory
    param_files = [
        os.path.join(share('swarm_agent'), 'config', 'agent_defaults.yaml'),
        os.path.join(share('swarm_bringup'), 'config', 'swarm.yaml'),
    ]

    actions = [ExecuteProcess(
        cmd=['MicroXRCEAgent', 'udp4', '-p', '8888'], name='microxrce_agent',
        output='screen')]

    for k in range(1, n + 1):
        proc = ExecuteProcess(
            cmd=px4_cmd(px4_dir, k), cwd=px4_dir, name=f'px4_{k}',
            env=px4_env(k, positions[k - 1], dict(os.environ), headless=headless),
            output='log')
        if k == 1:
            actions.append(proc)
        else:
            actions.append(TimerAction(period=10.0 + 4.0 * (k - 2), actions=[proc]))

    for k in range(1, n + 1):
        params = {
            'agent_id': k,
            **agent_spawn_params(k, positions),
            'role': 'leader' if k == leader_id else 'follower',
            'leader_id': leader_id,
            'swarm_ids': list(range(1, n + 1)),
            'formation_shape': cfg['formation_shape'],
        }
        actions.append(Node(
            package='swarm_agent', executable='drone_agent',
            name=f'drone_agent_{k}', output='screen',
            parameters=param_files + [params]))

    actions.append(Node(
        package='swarm_agent', executable='swarm_monitor',
        name='swarm_monitor', output='screen',
        parameters=param_files + [{
            'formation_shape': cfg['formation_shape'],
            'leader_id': leader_id,
            'log_dir': cfg['log_dir'],
        }]))

    if record_bag:
        actions.append(ExecuteProcess(
            cmd=['ros2', 'bag', 'record', '/swarm/agent_state', '/swarm/command'],
            output='screen'))
    return actions


def generate_launch_description():
    args = [
        ('num_drones', '3'), ('spacing', '3.0'), ('formation_shape', 'v'),
        ('leader_id', '1'), ('headless', 'false'),
        ('px4_dir', '~/PX4-Autopilot'), ('record_bag', 'false'),
        ('log_dir', '~/swarm_logs'),
    ]
    return LaunchDescription(
        [DeclareLaunchArgument(n, default_value=d) for n, d in args]
        + [OpaqueFunction(function=_launch_setup)])
