from setuptools import find_packages, setup

package_name = 'swarm_agent'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', [
            'config/px4_topics.yaml',
            'config/agent_defaults.yaml',
        ]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='maciej',
    maintainer_email='maintainer@example.com',
    description='Leader-follower UAV swarm agent: frame conversions and formation geometry',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'drone_agent = swarm_agent.drone_agent_node:main',
            'swarm_watch = swarm_agent.swarm_watch_node:main',
            'swarm_monitor = swarm_agent.swarm_monitor_node:main',
        ],
    },
)
