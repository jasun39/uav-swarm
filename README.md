# uav_swarm

Master's thesis project: a UAV swarm with a Leader-Follower architecture, built on
ROS 2 Jazzy, PX4 v1.17 SITL and Gazebo Harmonic.

Packages:
- `swarm_interfaces` - custom messages (`AgentState`, `SwarmCommand`)
- `swarm_agent` - per-UAV agent node (`drone_agent`) and console monitor (`swarm_watch`)
- `swarm_bringup` - launch files and simulation setup

Build (from the workspace root `~/ros2_px4_ws`):

    colcon build --packages-select swarm_interfaces swarm_agent swarm_bringup

## Running the swarm

Build (from `~/ros2_px4_ws`) and launch N x500 drones in one Gazebo world:

    colcon build --packages-select swarm_interfaces swarm_agent swarm_bringup
    source install/setup.bash
    ros2 launch swarm_bringup swarm.launch.py num_drones:=3 headless:=true

Launch arguments: `num_drones`, `spacing` (spawn grid, m), `formation_shape`,
`leader_id`, `headless`, `px4_dir` (default `~/PX4-Autopilot`), `record_bag`, `log_dir` (default `~/swarm_logs`).
`swarm_monitor` writes `<YYYYmmdd-HHMMSS>_states.csv` (every AgentState) and `_formation.csv`
(rms/max formation error of followers in MISSION, 10 Hz) to `log_dir`.
Formation spacing and leader waypoints live in `swarm_bringup/config/swarm.yaml`.

Commands (`command`: 1 = TAKEOFF, 2 = START_MISSION, 3 = HOLD, 4 = LAND; `target_id: 0` = all
drones; codes defined in `swarm_interfaces/msg/SwarmCommand.msg`). `-w N` makes `pub --once`
wait until all N agents are subscribed; without it only some agents may get the command:

    ros2 topic pub --once -w 3 /swarm/command swarm_interfaces/msg/SwarmCommand "{command: 1, target_id: 0, altitude: 5.0}"
    ros2 topic pub --once -w 3 /swarm/command swarm_interfaces/msg/SwarmCommand "{command: 4, target_id: 0, altitude: 0.0}"

Swarm status once per second (one line, all agents; `rate_hz` adjustable):

    ros2 run swarm_agent swarm_watch
    ros2 run swarm_agent swarm_watch --ros-args -p rate_hz:=2.0

### Arming without QGroundControl

PX4 refuses to arm with "No connection to the GCS" while `NAV_DLL_ACT > 0` (the x500
airframe sets it to 2). Note: `PX4_PARAM_NAV_DLL_ACT=0 ros2 launch ...` does NOT work for
this param, because the airframe's `param set-default NAV_DLL_ACT 2` runs after the
env override and replaces the (equal-to-default) value. Instead, run the committed helper:

    tools/perf/set_nav_dll_act.sh <N> 1

It must run while the instances are up; its arguments are `<last_instance> [first_instance=4] [px4_dir]`, so `<N> 1` covers instances 1 to N for N drones.

PX4 persists this per instance in `build/px4_sitl_default/rootfs/<k>/parameters.bson`, so it
is needed only once per instance (set it back to 2 with `px4-param --instance <k> set NAV_DLL_ACT 2`). Alternatively run QGroundControl.

Known: `gz sim` is not stopped when the launch is shut down with Ctrl+C; stop it with `pkill -f "gz sim"`.

## Analysis environment (conda)

`environment.yml` defines a conda environment for analysing results (pandas, matplotlib,
scipy, jupyter). It is for a separate terminal only: ROS 2 and PX4 must run on the system
`/usr/bin/python3`, so never activate it where you build or launch the swarm.

    conda env create -f environment.yml
    conda activate uav-swarm-analysis

The file uses only `conda-forge`. If a recent Miniconda still stops with
`CondaToSNonInteractiveError` (Terms of Service of the Anaconda `defaults` channels),
either accept them once with `conda tos accept ...` (the command is printed in the error)
or make conda-forge your only channel: `conda config --remove channels defaults` and
`conda config --add channels conda-forge`.
