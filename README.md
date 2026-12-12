# uav_swarm

Master's thesis project: a UAV swarm with a Leader-Follower architecture, built on
ROS 2 Jazzy, PX4 v1.17 SITL and Gazebo Harmonic.

Packages:
- `swarm_interfaces` - custom messages (`AgentState`, `SwarmCommand`)
- `swarm_agent` - per-UAV agent node (added later)
- `swarm_bringup` - launch files and simulation setup (added later)

Build (from the workspace root `~/ros2_px4_ws`):

    colcon build --packages-select swarm_interfaces

## Running the swarm

Build (from `~/ros2_px4_ws`) and launch N x500 drones in one Gazebo world:

    colcon build --packages-select swarm_interfaces swarm_agent swarm_bringup
    source install/setup.bash
    ros2 launch swarm_bringup swarm.launch.py num_drones:=3 headless:=true

Launch arguments: `num_drones`, `spacing` (spawn grid, m), `formation_shape`,
`leader_id`, `headless`, `px4_dir` (default `~/PX4-Autopilot`), `record_bag`.
Formation spacing and leader waypoints live in `swarm_bringup/config/swarm.yaml`.

Commands (`command`: 1 = TAKEOFF, 4 = LAND; `target_id: 0` = all drones):

    ros2 topic pub --once /swarm/command swarm_interfaces/msg/SwarmCommand "{command: 1, target_id: 0, altitude: 5.0}"
    ros2 topic pub --once /swarm/command swarm_interfaces/msg/SwarmCommand "{command: 4, target_id: 0, altitude: 0.0}"

### Arming without QGroundControl

PX4 refuses to arm with "No connection to the GCS" while `NAV_DLL_ACT > 0` (the x500
airframe sets it to 2). Note: `PX4_PARAM_NAV_DLL_ACT=0 ros2 launch ...` does NOT work for
this param, because the airframe's `param set-default NAV_DLL_ACT 2` runs after the
env override and replaces the (equal-to-default) value. Instead, once the instances are up:

    for i in 1 2 3; do ~/PX4-Autopilot/build/px4_sitl_default/bin/px4-param --instance $i set NAV_DLL_ACT 0; done

PX4 persists this per instance in `build/px4_sitl_default/rootfs/<k>/parameters.bson`, so it
is needed only once per instance (set it back to 2 the same way). Alternatively run QGroundControl.

Known: `gz sim` is not stopped when the launch is shut down with Ctrl+C; stop it with `pkill -f "gz sim"`.
