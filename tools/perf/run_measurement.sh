#!/bin/bash
# One measurement run, steps 2-4 of the method. The launch must already be running:
#   ros2 launch swarm_bringup swarm.launch.py num_drones:=N headless:=true \
#       formation_shape:=v log_dir:=<out_dir>
#   tools/perf/set_nav_dll_act.sh N &        # N >= 4 only, before TAKEOFF
# Usage: tools/perf/run_measurement.sh <N> <out_dir> [world=default]
# Needs a sourced ROS 2 + workspace environment. Afterwards: python3 tools/perf/analyze.py <out_dir>
# Cleanup between runs: stop the launch, then `pkill -f "[g]z sim"` (the gz server outlives it).
N=${1:?usage: run_measurement.sh <N> <out_dir> [world]}; D=${2:?}; W=${3:-default}
H=$(dirname "$0"); pub(){ ros2 topic pub --once -w "$N" /swarm/command swarm_interfaces/msg/SwarmCommand "$1" 2>&1 | tail -1; }
python3 "$H/wait_state.py" "$N" -1 120 || exit 1
T0=$(date +%s%N)
pub "{command: 1, target_id: 0, altitude: 5.0}"                       # TAKEOFF
python3 "$H/wait_state.py" "$N" 3 120 || echo HOVER_FAIL              # all HOVER
echo "time-to-hover (wall, incl. helper start) $(python3 -c "import sys;print(round((int(sys.argv[1])-int(sys.argv[2]))/1e9,1))" "$(date +%s%N)" "$T0") s"
"$H/sample.sh" rtf "$W" hover "$D"
pub "{command: 2, target_id: 0}"; M0=$(date +%s)                      # START_MISSION
sleep 8; "$H/sample.sh" rtf "$W" mission "$D"; "$H/sample.sh" top "$D"
python3 "$H/wait_state.py" "$N" 4 5
E=$(( $(date +%s)-M0 )); R=$((60-E-1)); [ $R -gt 0 ] || R=0; sleep $R                            # mission lasts 60 s
pub "{command: 4, target_id: 0}"                                      # LAND
python3 "$H/wait_state.py" "$N" 6 120
