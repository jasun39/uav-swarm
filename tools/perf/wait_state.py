#!/usr/bin/env python3
"""Wait until all agents report a given flight state on /swarm/agent_state.

Usage:  python3 tools/perf/wait_state.py <num_agents> <state> <timeout_s>
  state: FlightState value (0 IDLE, 3 HOVER, 4 MISSION, 6 LANDED, 7 ERROR),
         or -1 = just wait until all agents publish.
Needs a sourced ROS 2 + workspace environment. Exit 0 on success, 1 on timeout.
"""
import sys,time,rclpy
from rclpy.node import Node
from swarm_interfaces.msg import AgentState
n=int(sys.argv[1]); target=int(sys.argv[2]); tmo=float(sys.argv[3])
rclpy.init(); node=Node('wait_state'); st={}
node.create_subscription(AgentState,'/swarm/agent_state',lambda m: st.__setitem__(m.agent_id,m.flight_state),50)
t0=time.time(); last=0
while time.time()-t0<tmo:
    rclpy.spin_once(node,timeout_sec=0.2)
    if target>=0 and len(st)>=n and all(st.get(i)==target for i in range(1,n+1)):
        print("OK %.1f"%(time.time()-t0),st); sys.exit(0)
    if target<0 and len(st)>=n:
        print("ALL PUBLISHING %.1f"%(time.time()-t0),st); sys.exit(0)
    if time.time()-last>10: print(round(time.time()-t0),dict(sorted(st.items())),flush=True); last=time.time()
print("TIMEOUT",dict(sorted(st.items()))); sys.exit(1)
