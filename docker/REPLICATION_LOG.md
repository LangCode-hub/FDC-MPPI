---
venue: IROS
year: 2026
repo: LangCode-hub__FDC-MPPI
url: https://github.com/LangCode-hub/FDC-MPPI
commit: 58c9e9f
paper: "FDC-MPPI: Fast Disturbance-Compensated MPPI for Onboard Quadruped Navigation in Cluttered and Disturbed Environments"
languages: C++, Python
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.sh, docker/run_demo.py, docker/fdc_mppi_headless.launch, docker/patches/timeMarker.h
base_image: osrf/ros:noetic-desktop-full
gpu_required: "no"
data: none (bundled Gazebo world earth.world)
demo: "headless Gazebo: GO2 stands up and trots with FDC-MPPI (costmap/EDT + FR-MHE + MPPI) from (0,0) to goal (5.1, 2.0) through box obstacles and ramps; PASS = controller reports goal reached, no fall, no box contact"
run_command: docker build -t osrr/langcode-hub__fdc-mppi:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=45 osrr/langcode-hub__fdc-mppi:demo
result: partial
result_detail: "full pipeline runs headless (CPU, --cpus=3, RTF 0.15-0.25); 1 of 6 navigation runs reached the goal (run 6: goal within 0.42 m after 13.6 m detour, min box clearance 0.40 m, RESULT: PASS); 5 runs tripped the safety check (body tilted > 60 deg) at x = 1.4-2.7 m on the ramp section; paper reports 20/20 in Gazebo"
fixes: libxlsxwriter built from source (not packaged for Ubuntu 20.04); src/CMakeLists.txt tracked as text, turned into the toplevel.cmake symlink; headless launch copy without gzclient and RViz (author-specific rviz path), /clock at 1 kHz; fr_mhe_node.py not executable, run with python3; controller clock patched to follow sim time (timeMarker.h copy in the image) because CPU MPPI holds Gazebo at RTF ~0.15 and the wall-clock controller fell immediately; keyboard driven through a pipe; world copy with 1 ms physics step by default
image_size: 4.69 GB
build_minutes: 2
work_minutes: 95
date: "2026-12-13"
---

## Summary

FDC-MPPI releases the Gazebo simulation of its quadruped (Unitree GO2) local planner as a ROS Noetic catkin workspace. It contains a laser-to-costmap/EDT node, the FR-MHE disturbance-coefficient estimator (Python/NumPy), an MPPI planner built into Unitree's `unitree_guide` FSM controller (`junior_ctrl`), and the GO2 description and world. The workspace builds cleanly in `osrf/ros:noetic-desktop-full` after two small packaging fixes. The four-terminal, keyboard-driven README procedure is automated by a headless driver that feeds the keys `2` and `4` to the controller and records the base trajectory.

The released MPPI runs only on the CPU (`std::async`, N=250, T=195). The paper's custom CUDA kernels on a Jetson Orin NX are not in the release, so there is no GPU path and the GPU was not used. With `--cpus=3` the MPPI sampler uses about 2.4 cores and holds Gazebo at a real-time factor (RTF) of 0.15-0.25. The upstream controller times its 500 Hz loop and gait phase by wall clock, so in that state the robot fell within about 4 s of simulated time. I added a replication patch so the controller clock follows `/clock`. After that the robot trots stably. Navigation still ended in a fall on the ramp section in 5 of 6 runs; the one passing run reached the goal by a long detour around the ramps and obstacles. The method runs end to end and can reach the goal, but the paper's 20/20 Gazebo success rate was not reproduced on this CPU-limited setup, so the result is `partial`.

## Repository

- Root: static project page (`index.html`, `static/`, including the paper PDF and videos).
- `FDC-MPPI/src/unitree_guide/unitree_guide/src/control/MPPI.cpp`: MPPI over (vx, wz) on a unicycle model with spline-interpolated sparse controls, Butterworth-filtered noise, and EDT-based obstacle cost. Rollouts are scaled by k1/k2 from the FR-MHE estimates mu1..mu3.
- `.../src/FSM/State_Trotting.cpp`: MPPI worker thread (`ros::Rate(50)`), goal (5.1, 2.0) with a 0.42 m tolerance, key `3` = 30 N push for 2.5 s.
- `go2_costmap_demo`: `/go2/laser/scan` -> OccupancyGrid + EDT image.
- `fr_mhe_estimation`: FR-MHE at 100 Hz, publishes `/robot/mu_estimation`.
- `unitree_ros`: GO2 xacro with a laser, and `earth.world` with 4 boxes, 5 ramps (two with mu 0.3) and the goal marker.
- No tests, no Dockerfile, no CUDA code. The MPPI parameters in the code (N=250, T=195 x 0.05 s, wz +-0.4) differ from the paper's Table II (200 trajectories, 25 points x 40 ms, wz +-0.7).

## Steps

1. Read the README and the sources. This is ROS 1 Noetic + Gazebo 11, with a hard-coded goal and keyboard control (`KeyBoard.cpp` reads stdin with `select`/`read`, so a pipe works).
2. `Dockerfile` (FROM `osrf/ros:noetic-desktop-full`), first build: `E: Unable to locate package libxlsxwriter-dev`. libxlsxwriter is not packaged for focal, so I build RELEASE_1.1.5 from source (needed by `robot_state_collector`).
3. `FDC-MPPI/src/CMakeLists.txt` is tracked as a 49-byte text file holding the path to `toplevel.cmake`, not as a symlink. In the image it is replaced by the symlink before `catkin_make`. The catkin build then succeeded (about 1 min). The image runs as non-root user `fdc`.
4. `docker/fdc_mppi_headless.launch` is a copy of `gazeboSim.launch` with `gui:=false headless:=true` and no RViz node (upstream points it at `/home/cai/Desktop/mppivisualization.rviz`). `docker/run_demo.py` starts the launch file, `laser_to_costmap` and `python3 fr_mhe_node.py` (the script is mode 100644 in git, so `rosrun` cannot run it), then `junior_ctrl` with stdin as a pipe.
5. Run 1 (upstream code and world, `--cpus=3`): the robot stood up, then fell about 4 s of simulated time after trotting started (`[ERROR] The setTau function meets Nan`). RTF during trotting was 0.14.
6. Diagnosis:
   - Gazebo alone with the upstream world (0.2 ms step, 5000 Hz): RTF 0.47, with the physics thread at 100% of one core.
   - With a 1 ms step: RTF 1.00. `junior_ctrl` in Passive/FixedStand is cheap.
   - As soon as MPPI is enabled (key `4`), `junior_ctrl` uses about 240-325% CPU and RTF drops to 0.14 (about 8 MPPI cycles per wall-second, about 0.4 CPU-seconds per cycle).
   - `unitree_guide` paces its FSM (`absoluteWait`) and the trot `WaveGenerator` phase with `gettimeofday`. At RTF 0.14 the gait therefore runs about 7x too fast for the physics.
7. Fix: `docker/patches/timeMarker.h` is copied over the image's copy of `include/common/timeMarker.h` (build arg `SIM_CLOCK_PATCH=0` skips it). It returns `ros::Time::now()` when `use_sim_time` is set, after `waitForValid()`. The headless launch sets `pub_clock_frequency` to 1000 so the sim clock has 1 ms resolution. Upstream behaviour without sim time is unchanged.
8. Run 4 (patched controller, upstream world): the robot trotted stably at 0.6-0.8 m/s and reached x = 2.6 m. At 15.3 s sim the log shows `Switched from trotting to passive` (FSM safety check, body tilt > 60 deg), and the robot lay at (2.44, 0.30). I added fall and stuck detection to the driver (safety-trip message, 20 s sim without 0.1 m progress).
9. Runs 5-8. In each "tripped" run the safety check fired and the robot fell over:
   - Run 5 (upstream 0.2 ms world): tripped at x ~ 2.7.
   - Run 6 (1 ms world): **PASS**. MPPI routed south around the ramps and the boxes (y down to -1.6), then north to the goal. The controller logged `already reach it`; final distance 0.45 m after settling. 59 s sim, 281 s wall, RTF 0.21.
   - Run 7 (1 ms world): tripped at 4.2 s sim, at (1.39, 0.50), 0.16 m from box 2.
   - Run 8 (1 ms world, `DEMO_DISTURBANCE=1`, 30 N push): tripped at 11.6 s sim, at (2.37, 0.24).
   I set the 1 ms world copy as the demo default (`DEMO_PHYSICS_STEP=0.001`; empty = upstream world) because it doubles Gazebo's headroom. The evidence for it is weak: one pass out of three runs, versus none out of three with the upstream step.
10. FR-MHE: estimates are noisy (mu1..mu3 roughly 0-1.3) while the robot moves. In run 6, after the robot stopped at the goal (zero input), the estimator diverged (mu3 -> -3e15 -> 3.2e38). The node then crashed with `float too large to pack with f format`. This happened after the goal, so it did not affect the result. It is upstream behaviour without excitation. The driver now reports mu at the moment the goal is reached.
11. GPU: not used. The release has no CUDA path; nvidia-smi at the start showed 35 C and 0% utilisation, but no GPU run was needed. Every container was run with `--cpus=3` and `-e NVIDIA_VISIBLE_DEVICES=void`, at most two in parallel. Host load was high (load average about 25 on 16 cores from other jobs).

## Result

Run 6 (default settings, `--cpus=3`):

```
[demo] starting Gazebo headless (earth_demo.world, physics step 0.001 s) and spawning the GO2 ...
[demo] standing, base at (0.06, -0.11, 0.35)
[demo] key '4': FixedStand -> Trotting with FDC-MPPI navigation to (5.1, 2.0)
[demo] t=   10s sim=  2.8s base at (0.89, -0.31, 0.31), distance to goal 4.80 m
...
[demo] t=  263s sim= 42.5s base at (5.51, 1.78, 0.33), distance to goal 0.47 m
[demo] ---- summary ----
[demo] goal reached (controller message): True
[demo] final base pose (5.50, 1.79, 0.31), distance to goal 0.45 m
[demo] navigation time 280.9 s wall, 59.2 s sim (real-time factor 0.21)
[demo] path length 13.61 m, min base height 0.27 m, min clearance of base centre to box obstacles 0.40 m
[demo] MPPI commands logged: 2131; FR-MHE estimates received: 4797, last mu = [0.0, -0.0, 3.199421524499164e+38]
[demo] RESULT: PASS
```

Typical failing run (run 7):

```
[demo] controller safety check tripped (body tilted > 60 deg): trotting -> passive
[demo] final base pose (1.39, 0.50, 0.19), distance to goal 4.00 m
[demo] navigation time 18.2 s wall, 4.2 s sim (real-time factor 0.23)
[demo] RESULT: FAIL
```

| run | world step | controller clock | outcome |
|---|---|---|---|
| 1 | 0.2 ms (upstream) | wall (upstream) | fell at 4 s sim (NaN torques) |
| 2-3 | 1 ms | wall (upstream) | fell at 4 s sim |
| 4, 5 | 0.2 ms (upstream) | sim (patched) | safety trip at x 2.6-2.7 (ramps) |
| 6 | 1 ms | sim (patched) | **goal reached**, 13.6 m detour |
| 7 | 1 ms | sim (patched) | safety trip at (1.39, 0.50) |
| 8 | 1 ms + 30 N push | sim (patched) | safety trip at (2.37, 0.24) |

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/LangCode-hub__FDC-MPPI.git
cd LangCode-hub__FDC-MPPI
docker build -t osrr/langcode-hub__fdc-mppi:demo .
# default demo (1 ms physics step, sim-time controller clock); writes logs to a temp dir in the container
docker run --rm --cpus=3 osrr/langcode-hub__fdc-mppi:demo
# keep trajectory.csv and node logs
mkdir -p <out> && chmod 777 <out>
docker run --rm --cpus=3 -e DEMO_OUTPUT_DIR=/out -v <out>:/out osrr/langcode-hub__fdc-mppi:demo
# variants: unmodified upstream world, disturbance push, upstream wall-clock controller
docker run --rm --cpus=3 -e DEMO_PHYSICS_STEP= osrr/langcode-hub__fdc-mppi:demo
docker run --rm --cpus=3 -e DEMO_DISTURBANCE=1 osrr/langcode-hub__fdc-mppi:demo
docker build --build-arg SIM_CLOCK_PATCH=0 -t osrr/langcode-hub__fdc-mppi:wallclock .
```

On a host with a default `nvidia` Docker runtime, add `-e NVIDIA_VISIBLE_DEVICES=void` (the demo is CPU only). A run takes 1-6 min wall. Giving the container more cores raises the RTF.

## Limitations / notes

- Success rate here was 1/6 (1/3 with the default 1 ms world), against 20/20 in the paper's Table III. The main suspect is compute. The released CPU MPPI costs about 0.4 CPU-seconds per cycle, while the paper reports 2.42 ms with CUDA kernels that are not released. With 3 CPUs, Gazebo runs at RTF 0.15-0.25, and the sim-clock patch is needed for the controller to work at all. Other possible causes: the code's MPPI parameters differ from the paper's Table II, the physics step (0.2 ms upstream vs 1 ms default here), and a heavily loaded shared host. A run with more cores or real-time Gazebo was not attempted, because all our runs were limited to `--cpus=3`.
- The demo does not compare against vanilla MPPI (README: set mu1..mu3 to 1.0 in `MPPI.cpp`). With this success rate, a 20-run comparison would not be meaningful here.
- The FR-MHE estimator diverges and crashes once the robot is stationary (upstream behaviour, after the goal).
- The obstacle check in the driver uses the base centre against the 4 box footprints only, not the full body. Contact with boxes is also caught indirectly through falls.
- `setProcessScheduler` (SCHED_FIFO) fails without privileges and only prints an error; this is harmless.
- Upstream issues worth reporting: the RViz path in `gazeboSim.launch` is author-specific; `src/CMakeLists.txt` is not a symlink; `fr_mhe_node.py` is not executable; libxlsxwriter is not in Ubuntu 20.04 apt; the wall-clock controller is unstable when Gazebo is below real time.

**Reviewer note:** kept as *partial*, at its lower edge: the whole pipeline runs, but only 1 of 6 navigation runs reached the goal (paper: 20/20 in Gazebo), on a heavily loaded host at 0.15-0.25x real time with a replication-side clock patch. The low success rate may come from the slow simulation rather than the method; the paper's CUDA path, which would run much faster, is not released.
