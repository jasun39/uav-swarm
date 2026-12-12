#!/bin/bash
# Set NAV_DLL_ACT=0 (no GCS-loss action) on PX4 SITL instances FIRST..LAST, as each comes up.
# Usage: tools/perf/set_nav_dll_act.sh <last_instance> [first_instance=4] [px4_dir=~/PX4-Autopilot]
# Waits until the instance has loaded its parameters (parameter index > 0) before setting;
# setting earlier is silently ineffective. Retries and verifies the value. Run it in the
# background right after starting the launch, and before sending TAKEOFF.
LAST=${1:?usage: set_nav_dll_act.sh <last_instance> [first] [px4_dir]}
FIRST=${2:-4}
B=${3:-$HOME/PX4-Autopilot}/build/px4_sitl_default/bin/px4-param
for k in $(seq "$FIRST" "$LAST"); do
  for i in $(seq 1 150); do
    idx=$("$B" --instance "$k" show NAV_DLL_ACT 2>/dev/null | grep -oP 'NAV_DLL_ACT \[\K[0-9]+')
    if [ -n "$idx" ] && [ "$idx" -gt 0 ]; then break; fi; sleep 2; done
  sleep 1
  for j in 1 2 3; do
    "$B" --instance "$k" set NAV_DLL_ACT 0 >/dev/null
    v=$("$B" --instance "$k" show NAV_DLL_ACT | grep NAV_DLL_ACT); echo "inst $k: $v"
    echo "$v" | grep -q ': 0$' && break; sleep 2
  done
done
