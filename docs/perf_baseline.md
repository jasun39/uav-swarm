# Performance baseline: how many drones can this machine simulate

Task 9, last task of Stage A. Headless measurements of the Leader-Follower swarm
(PX4 v1.17 SITL + Gazebo Harmonic + ROS 2 Jazzy) for N = 3, 5, 8 and 10 drones.

## Machine

| Item | Value |
|---|---|
| CPU | Intel Core i7-12700KF, 12 cores (8 P + 4 E), 20 threads, max 5.0 GHz |
| RAM | 31 GiB (about 8.0 GiB already in use by the desktop before any launch) |
| GPU | NVIDIA GeForce RTX 3070, driver 620.73.04 (unused in headless runs) |
| OS | Zorin OS 18.2 (Ubuntu 24.04 base), kernel 7.0.0-44-generic |
| PX4 | v1.17.0 (`git describe --tags`), `px4_sitl_default` |
| ROS 2 | Jazzy |
| Gazebo | Harmonic, `gz sim --versions` = 8.15.0 |

## Method

Launch (one per N, from a clean state, no PX4 / gz / agent processes running):

    ros2 launch swarm_bringup swarm.launch.py num_drones:=N headless:=true \
        formation_shape:=v log_dir:=/tmp/claude-1000/t9_logs/N<N>

Spawn grid: 3.0 m along east, leader is agent 1. PX4 instance k >= 2 starts at
10 + 4(k-2) s after the launch, so instance 8 starts at about 34 s and instance 10 at
about 42 s. Sequence per run:

1. Wait until all N agents publish `/swarm/agent_state`.
2. `ros2 topic pub --once -w N /swarm/command swarm_interfaces/msg/SwarmCommand "{command: 1, target_id: 0, altitude: 5.0}"` (TAKEOFF); wait until all N agents report state 3 (HOVER).
3. START_MISSION: `{command: 2, target_id: 0}` (same `-w N`). Leader flies the swarm.yaml
   rectangle [15,0] -> [15,15] -> [0,15] -> [0,0] at z = -5 m, 2 m/s (about 34 s), then
   holds the last waypoint. Mission runs 60 s from START_MISSION.
4. LAND `{command: 4, target_id: 0}`; wait until all agents report state 6 (LANDED).

Sampling:

- RTF: `gz topic -e -t /world/default/stats -n 20 | grep real_time_factor`
  (world name found with `gz topic -l | grep stats`), once in HOVER and once about
  8 s into MISSION; mean and min of 20 samples.
- CPU: `top -b -n 3 -d 2` about 8 to 14 s into MISSION. The first top iteration is the
  average since boot and is discarded; iterations 2 and 3 are averaged. "CPU %" is
  100 - idle over all 20 logical CPUs. Per-process figures are in core-% (100 = one
  full logical CPU). The gz server shows up as `ruby`.
- RAM: `free -m` (used) in MISSION.
- Formation error and safety: `formation.csv` / `states.csv` written by `swarm_monitor`,
  analysed over the mission window [first leader MISSION row, +60 s] (cut at the LAND
  command if that comes first). Moving phase = until the leader's last motion
  (speed > 0.3 m/s), settled = 3 s or more after that. Minimum pairwise distance is the
  minimum 3D distance between two agents that are both airborne (z < -1) using the
  latest positions at most 0.5 s old.

Scripts (in `tools/perf/`, system python3 / bash, paths as arguments, no CSVs):

| Script | Use |
|---|---|
| `set_nav_dll_act.sh <last> [first=4] [px4_dir]` | sets `NAV_DLL_ACT=0` per instance once it has loaded params, verifies |
| `wait_state.py <N> <state> <timeout_s>` | waits until all N agents report a flight state (-1 = all publishing) |
| `sample.sh rtf <world> <label> <out_dir>` / `sample.sh top <out_dir>` | RTF (20 samples) and `top -b -n 3 -d 2` + `free -m` |
| `run_measurement.sh <N> <out_dir> [world]` | TAKEOFF, HOVER wait, START_MISSION, sampling, 60 s, LAND |
| `analyze.py <out_dir>` | all formation / safety / seq / CPU numbers below |

To repeat a run (each in an environment with ROS 2 Jazzy and the workspace sourced):

    ros2 launch swarm_bringup swarm.launch.py num_drones:=8 headless:=true \
        formation_shape:=v log_dir:=/tmp/perf/N8 > /tmp/perf/N8_launch.log 2>&1 &
    tools/perf/set_nav_dll_act.sh 8 &          # instances 4..8; N <= 3 needs nothing
    tools/perf/run_measurement.sh 8 /tmp/perf/N8
    python3 tools/perf/analyze.py /tmp/perf/N8
    pkill -f "[g]z sim"                        # after stopping the launch; gz outlives it

Between runs there must be no `bin/px4`, `gz sim`, `MicroXRCEAgent`, `drone_agent` or
`swarm_monitor` process. One run per N was done, so the numbers are single samples.

## Results

Headless, V formation, single run per N.

| N | RTF hover mean / min | RTF mission mean / min | CPU % (top, 20 threads) | load avg (1 min) | RAM used (MiB) | all in MISSION | time to HOVER (s) |
|---|---|---|---|---|---|---|---|
| 3 | 0.9995 / 0.9958 | 0.9992 / 0.9963 | 3.8 | 0.78 | 8276 | yes | 10.3 |
| 5 | 0.9999 / 0.9988 | 1.0000 / 0.9994 | 16.6 | 2.50 | 8372 | yes | 10.0 |
| 8 | 0.9998 / 0.9967 | 1.0000 / 0.9992 | 14.5 | 6.21 | 8665 | yes | 10.0 |
| 10 | 0.9997 / 0.9965 | 0.9999 / 0.9973 | 33.0 | 8.00 | 8694 | yes | 11.7 |

Gazebo's RTF is capped near 1.0 (the world runs at real time when the machine keeps up),
so RTF cannot show headroom: it only shows whether the limit has been hit. Headroom is
read from the CPU sums below. RTF min over all runs and phases is >= 0.995.

Time to HOVER is wall-clock from just before the TAKEOFF publish to the HOVER detection
(includes about 2 s of Python start-up of the helper, so subtract about 2 s for the
drone-only time; the helper itself measured 7.9 to 8.1 s for N = 3, 5, 10).

Per-group CPU in MISSION (core-%, sum over processes; 100 = one logical CPU):

| N | px4 (xN) | gz sim | drone_agent (xN) | MicroXRCEAgent | swarm_monitor | sum of ours |
|---|---|---|---|---|---|---|
| 3 | 41 | 27 | 12 | 3 | 1 | 84 |
| 5 | 90 | 40 | 26 | 5 | 2 | 162 |
| 8 | 199 | 63 | 61 | 8 | 4 | 335 |
| 10 | 283 | 76 | 86 | 9 | 4 | 458 |

The "CPU %" column from the total idle figure is noisy (N = 5 reads higher than N = 8;
other desktop processes, for example the browser and the Claude app at 15 to 25 core-%,
share the machine and top was sampled only twice for 2 s). The sum of our own processes
is the more reliable trend: 84 / 162 / 335 / 458 core-%, that is about 28 / 32 / 42 / 46
core-% per drone for N = 3 / 5 / 8 / 10. The per-drone cost rises with N (the shared gz
server, XRCE agent and DDS traffic grow, and agent states are exchanged all-to-all), so
the growth is slightly super-linear.
PX4 is the largest consumer (about 28 core-% per instance at N = 10), headless gz sim is cheap.
The CPU has 12 physical cores and 20 hardware threads; hyper-threads are not full cores,
so 458 core-% means about 4.6 busy logical CPUs, not 4.6 of 20 full cores.

Formation error and distances. Window for the error columns: first leader MISSION row to 60 s later (cut at LAND); min distance columns as labelled. rms in m:

| N | rms moving median / p95 | rms settled median / p95 | max_error max (whole window) | max_error max after t0+2 s | min pairwise distance, whole run (takeoff to landing) | min pairwise distance, t0+2 s to LAND (after the start transient) | seq gaps |
|---|---|---|---|---|---|---|---|
| 3 | 2.22 / 2.49 | 0.046 / 0.095 | 2.61 | 2.61 | 1.36 m (1-2, in HOVER) | 2.71 m (1-3) | 0 |
| 5 | 2.26 / 2.49 | 0.046 / 0.095 | 2.61 | 2.61 | 1.39 m (1-2, in HOVER) | 2.68 m (1-3) | 0 |
| 8 | 2.29 / 2.57 | 0.034 / 0.109 | 3.60 | 2.73 | 1.45 m (1-2, in HOVER) | 2.69 m (1-2) | 0 |
| 10 | 2.23 / 2.51 | 0.038 / 0.101 | 15.20 | 3.17 | 1.45 m (1-2, in HOVER) | 2.72 m (1-3) | 0 |

Notes on the table:

- **HOVER is not "in formation".** All agents report HOVER while the rear-row followers are
  still flying to their V slots. The monitor only writes rows once followers are in
  MISSION, so the formation error is first seen at START_MISSION.
- **Mission-start transient (explained from the CSVs).** At START_MISSION (t0):
  N = 3 has no transient (max_error 0.12 m). At N = 8 followers 6 to 8 are already moving
  at about 2.4 to 7.5 m/s (the last state sample at or before t0 gives up to 8.6 m/s for
  agent 8), at N = 10 the rear followers 6 to 10 are 9 to 10 m from their slots and moving at
  3.6 to 11.3 m/s (agent 10 about 11 m/s). The error then decays within about 1 to 2 s as they
  arrive. Probable cause (not verified): START_MISSION was sent as soon as all agents
  reported HOVER, while the rear-row followers were still converging to their slots; the
  further back the slot, the later the follower arrives, so it grows with N. The 3.6 m (N = 8)
  and 15.2 m (N = 10) maxima therefore come from slot convergence, not from CPU load
  or controller lag (RTF is about 1.0 and the settled error is the same for all N).

- The moving-phase rms of about 2.2 m is the tracking lag of the followers behind a leader
  that moves at 2 m/s; it is the same for every N, so it is a property of the controller
  and not of the load. The settled error is about 4 cm median, about 10 cm p95.
- Mission start transient: in the first 1 to 2 s after START_MISSION the monitor reports a
  large error that decays quickly: max_error 3.6 m (N = 8) and 15.2 m (N = 10), rms up to
  6.0 m (N = 10). Without the first 2 s the maxima are 2.6 to 3.2 m. The 15 m value is a
  single decaying burst, not sustained.
- Minimum distance (see also the safety list below): no collision happened, no agent crashed, flipped, disarmed or landed
  in MISSION (altitude stayed between -5.03 and -4.49 m, all agents stayed in state 4
  until LAND, all reached LANDED). The closest approach is NOT in the mission but in
  HOVER, shortly after takeoff: follower 2 (spawned 3 m east of the leader) moves to its
  V slot and passes within 1.36 to 1.45 m of the leader (about 1.4 m horizontally, same altitude).
  This happened at every N, so it is a property of slot assignment for follower 2,
  not of N. The "about 2.7 m" in the last column holds only after the start transient
  (t0 + 2 s); the minima inside the whole mission window are lower, see below.
- Approaches closer than the 3 m slot spacing (all without collision, no avoidance exists):
  HOVER, pair 1-2: 1.36 m (N = 3), 1.39 m (N = 5), 1.45 m (N = 8, 10);
  mission start, N = 8: 2.06 m (agents 6-8, t0 + 0.08 s);
  mission start, N = 10: 1.64 m (agents 6-8, t0 + 0.19 s).
  Both mission-start cases are rear followers converging at high speed (see the transient).
- seq: `AgentState.seq` was continuous (no gaps) for every agent in every run; there
  was no loss between the agents and `swarm_monitor`.
- The launch log stays small (0.14 to 0.48 MB) even for N = 10.

## Decision

Criterion from the plan: largest N with RTF >= 0.9 and all drones reaching MISSION.

- Measured maximum: every tested N, up to **N = 10**, meets it (RTF about 1.00 with a minimum
  >= 0.995 in both HOVER and MISSION, all agents in MISSION, no seq gaps). The machine's
  limit was not found. RTF is capped near 1.0 and cannot show headroom; the CPU sum can: our
  processes use about 4.6 busy logical CPUs at N = 10 (of 20 threads on 12 cores; load
  average 8.0), so there is headroom. Unmeasured estimate only: something above N = 10
  may still be feasible; this was not tested.
- **Decision: maximum swarm size for the experiments N = 10** (measured, not extrapolated).
- **Recommended experiment set: N in {3, 5, 8, 10}.** N = 5 is the default for
  scenario development, N = 8 and N = 10 for scale experiments. A leader-loss scenario
  with election needs N >= 3 so that there are at least two followers.

## Implications for the experiment protocol

- Do not treat HOVER as "in formation". Send START_MISSION only after the formation error
  has settled (for example all followers within 0.5 m of their slot, or a fixed settle time
  after the last agent reaches HOVER), or exclude the first about 2 s of MISSION from the metrics.
- Until collision avoidance exists, the start of the mission and the HOVER slot
  transition are the unsafe moments (down to 1.4 m between agents).

## Caveats

- Headless only. With the Gazebo GUI the rendering costs extra CPU and GPU time, so
  the RTF with the GUI will be lower; this table is the cost of the simulation itself.
  Do not run the GUI for the large-N experiments.
- `NAV_DLL_ACT = 0` (GCS loss action disabled) had to be set per PX4 instance. Instances
  1 to 3 already had it; instances 4 to 10 were set to 0 with
  `px4-param --instance k set NAV_DLL_ACT 0` (persisted in `rootfs/k`). The x500 default is 2
  and without a GCS arming is denied. A new instance k >= 11 needs the same, before TAKEOFF.
  The value must be set after the instance loaded its parameters: setting it
  immediately after the instance is reachable was silently ineffective for instance 8 in
  the first N = 8 attempt (agent 8 went to ERROR after the arm timeout; the run was
  discarded and repeated). The state machine behaved as designed (bounded arm retries, then ERROR).
- No collision avoidance yet. Followers spawn in a line east of the leader and cross
  paths to reach their V slots; the HOVER-phase approach of 1.4 m between the leader and
  follower 2 is the real data point for the anti-collision TODO. The mission-phase
  minimum of about 2.7 m is with the present 3 m slot spacing.
- `t` in both CSV files is the `swarm_monitor` receive time (wall clock), not the
  sample time on the drone; timing figures (mission start, leader stop) are accurate to
  about 0.1 s.
- Single run per N; top was sampled for 3 x 2 s. CPU totals have noise of several percent
  (see above), RTF samples are 20 messages (about 20 s of sim time).
- Mission window: for N = 3 the LAND command was sent later than 60 s, the analysis
  window is still the first 60 s after START_MISSION; the N = 5, 8, 10 runs sent LAND at about
  59 to 60.5 s.
- Raw CSVs are not committed (`*.csv` is gitignored).
