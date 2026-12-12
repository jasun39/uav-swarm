import os
import subprocess
import sys

import pytest


@pytest.mark.parametrize('value', ['0.0', '-1.0'])
def test_non_positive_mission_speed_exits_2(value):
    proc = subprocess.run(
        [sys.executable, '-m', 'swarm_agent.drone_agent_node', '--ros-args',
         '-p', f'mission_speed:={value}'],
        capture_output=True, text=True, timeout=30, env=dict(os.environ))
    assert proc.returncode == 2, proc.stderr
    assert 'mission_speed' in proc.stderr
