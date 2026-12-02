# uav_swarm

Master's thesis project: a UAV swarm with a Leader-Follower architecture, built on
ROS 2 Jazzy, PX4 v1.17 SITL and Gazebo Harmonic.

Packages:
- `swarm_interfaces` - custom messages (`AgentState`, `SwarmCommand`)
- `swarm_agent` - per-UAV agent node (added later)
- `swarm_bringup` - launch files and simulation setup (added later)

Build (from the workspace root `~/ros2_px4_ws`):

    colcon build --packages-select swarm_interfaces
