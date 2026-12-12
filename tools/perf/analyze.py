#!/usr/bin/env python3
"""Analyse one perf run directory (the launch's log_dir, optionally with top.txt).

Usage:  python3 tools/perf/analyze.py <run_dir>

Reads <run_dir>/*_states.csv and *_formation.csv (and top.txt if present) and prints:
seq gaps, flight-state transitions, formation rms/max error (moving / settled),
minimum pairwise 3D distance of airborne agents (z < -1), and CPU/load from top.
Mission window = first leader MISSION row .. +60 s, cut 0.3 s before the first LAND.
"""
import csv,glob,math,sys,statistics as st,re
if len(sys.argv)!=2 or not glob.glob(sys.argv[1]+'/*_states.csv'):
    print(__doc__); sys.exit(2)
d=sys.argv[1]
S=list(csv.DictReader(open(glob.glob(d+'/*_states.csv')[0])))
F=list(csv.DictReader(open(glob.glob(d+'/*_formation.csv')[0])))
print("rows states",len(S),"formation",len(F))
by={}
for r in S: by.setdefault(int(r['agent_id']),[]).append(r)
tot_gaps=0
for a,rs in sorted(by.items()):
    seq=[int(r['seq']) for r in rs]
    gaps=sum(1 for i in range(1,len(seq)) if seq[i]!=seq[i-1]+1)
    missing=sum(seq[i]-seq[i-1]-1 for i in range(1,len(seq)) if seq[i]>seq[i-1]+1)
    tot_gaps+=gaps
    print("agent",a,"rows",len(rs),"gaps",gaps,"missing",missing,"seq",seq[0],seq[-1])
    # flight_state transitions
    tr=[];prev=None
    for r in rs:
        if r['flight_state']!=prev: tr.append((round(float(r['t']),1),r['flight_state'])); prev=r['flight_state']
    print("  transitions",tr)
print("total seq gaps",tot_gaps)
lid=int(S[0]['leader_id'])
L=[r for r in by[lid] if r['flight_state']=='4']
t0=float(L[0]['t']); tend=t0+60
lv=[float(r['t']) for a in by for r in by[a] if float(r['t'])>t0+5 and r['flight_state']!='4']
land_t=min(lv) if lv else None
print("first agent leaves MISSION (LAND) at t0+%.1f"%(land_t-t0) if land_t else "no LAND seen")
if land_t: tend=min(tend,land_t-0.3)
print("mission t0 %.1f"%t0)
mov=[float(r['t']) for r in L if float(r['t'])<=tend and math.hypot(float(r['vx']),float(r['vy']))>0.3]
tstop=max(mov); print("last leader motion %.1f (moving phase %.1f s)"%(tstop,tstop-t0))
def q(v,p): v=sorted(v); return v[min(len(v)-1,int(p*len(v)))]
def rep(name,v):
    if not v: print(name,"EMPTY"); return
    print(name,"n=%d median=%.3f p95=%.3f max=%.3f"%(len(v),st.median(v),q(v,.95),max(v)))
FW=[r for r in F if t0-1<=float(r['t'])<=tend]
rep("rms ALL window",[float(r['rms_error']) for r in FW])
rep("rms moving",[float(r['rms_error']) for r in FW if float(r['t'])<=tstop])
rep("rms settled(+3s)",[float(r['rms_error']) for r in FW if float(r['t'])>tstop+3])
rep("max_error window",[float(r['max_error']) for r in FW])
print("n_agents values",sorted(set(r['n_agents'] for r in FW)))
# unexpected state change in mission window
for a,rs in sorted(by.items()):
    bad=[(round(float(r['t']),1),r['flight_state']) for r in rs if t0<float(r['t'])<=tend and r['flight_state']!='4']
    if bad: print("agent",a,"left MISSION in window:",bad[:3])
# pairwise min distance (airborne z<-1), latest-known positions within 0.5s
ev=sorted(S,key=lambda r:float(r['t']))
latest={}; best=(1e9,None,None); bestm=(1e9,None,None)
for r in ev:
    t=float(r['t']); a=int(r['agent_id']); p=(float(r['x']),float(r['y']),float(r['z']))
    latest[a]=(t,p)
    if p[2]>=-1: continue
    for b,(tb,pb) in latest.items():
        if b==a or t-tb>0.5 or pb[2]>=-1: continue
        dd=math.dist(p,pb)
        if dd<best[0]: best=(dd,(a,b),t); bestp=(p,pb)
        if t0<=t<=tend and dd<bestm[0]: bestm=(dd,(a,b),t)
print("min pairwise 3D (airborne, whole run): %.2f m pair %s t=%.1f (t-t0=%.1f)"%(best[0],best[1],best[2],best[2]-t0))
print("min pairwise 3D (mission window): %.2f m pair %s t=%.1f (t-t0=%.1f)"%(bestm[0],bestm[1],bestm[2],bestm[2]-t0))
print("  positions at whole-run min:",best[1],bestp)
for a,rs in sorted(by.items()):
    zs=[float(r['z']) for r in rs if t0+5<float(r['t'])<=tend]
    print("agent",a,"z in mission min/max %.2f %.2f"%(min(zs),max(zs)) if zs else "")
# top parse
try:
    txt=open(d+'/top.txt').read().split('\ntop - ')
    its=txt[-2:]
    idle=[];grp={}
    for it in its:
        m=re.search(r'([\d,.]+) be',it); idle.append(float(m.group(1).replace(',','.')))
        lm=re.search(r'load average: ([\d,. ]+)',it)
        for line in it.splitlines():
            p=line.split()
            if len(p)>=12 and p[0].isdigit():
                cmd=p[11]; cpu=float(p[8].replace(',','.'))
                g={'ruby':'gz sim','px4':'px4','drone_a+':'drone_agent','MicroXR+':'MicroXRCEAgent','swarm_m+':'swarm_monitor'}.get(cmd,'other:'+cmd)
                grp.setdefault(g,[]).append(cpu)
    print("CPU total used %% (iters 2,3): %s mean %.1f"%([round(100-i,1) for i in idle],100-sum(idle)/len(idle)))
    print("load:",lm.group(1) if lm else None)
    for g,v in sorted(grp.items(),key=lambda kv:-sum(kv[1])):
        if not g.startswith('other') or sum(v)/2>5: print("  %-16s core-%% (sum/iter) %.1f"%(g,sum(v)/2))
except Exception as e: print("top parse err",e)
