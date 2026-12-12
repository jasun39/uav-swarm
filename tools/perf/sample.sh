#!/bin/bash
# Sampling commands used for the perf baseline (run with ROS + gz available).
# Usage: tools/perf/sample.sh rtf <world> <label> <out_dir>   # 20 samples of real_time_factor
#        tools/perf/sample.sh top <out_dir>                    # top (3 x 2 s) + free -m
# Find the world name with: gz topic -l | grep stats   (e.g. /world/default/stats)
mkdir -p "${4:-${2:-.}}" 2>/dev/null
case "$1" in
  rtf) gz topic -e -t "/world/$2/stats" -n 20 | grep real_time_factor \
         | awk '{s+=$2; if(min==""||$2<min)min=$2} END{print "rtf mean",s/NR,"min",min,NR}' \
         | tee "$4/rtf_$3.txt" ;;
  top) top -b -n 3 -d 2 > "$2/top.txt"; free -m | tee "$2/free.txt" ;;
  *) echo "usage: see header"; exit 1 ;;
esac
