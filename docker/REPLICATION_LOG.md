---
venue: RAL
year: 2024
repo: pariaspe__minimal_sensing_exploration
url: https://github.com/pariaspe/minimal_sensing_exploration
commit: 5fe4c35
paper: Exploring Unstructured Environments Using Minimal Sensing on Cooperative Nano-Drones
languages: Python (launch/mission/eval); C++ (method in authors' Aerostack2 fork)
ros: ROS 2 Humble (Aerostack2 fork, Ignition Gazebo Fortress)
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/demo/run_demo.bash, docker/demo/monitor.py, docker/config/exploration_sim.yaml, docker/sim/models/multi_ranger/, docker/sim/worlds/cluttered.sdf
base_image: osrf/ros:humble-desktop
gpu_required: optional
data: synthetic (Gazebo world built for the replication)
demo: 3 simulated quadrotors with a 4-beam multi-ranger surrogate run the authors' explore.py + evaluate.py and the fork's scan-to-grid, map server, frontier allocator, A* planner, explorer and safeguard in a 7x7 m walled arena; prints explored area and path lengths
run_command: docker build -t osrr/pariaspe__minimal_sensing_exploration:demo . && docker run --rm --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all -e ROS_DOMAIN_ID=7 osrr/pariaspe__minimal_sensing_exploration:demo
result: partial
result_detail: "Gazebo sim stand-in for the Crazyflie hardware: 3 drones explored 36.6 m2 of the 49 m2 arena in about 90 s (cf0 7.8 m, cf1 6.5 m, cf2 11.7 m, closest wall 0.30 m) -> RESULT: PASS. Over 4 full runs: 27-39 m2. The explorers never finish on their own (frontier-allocation deadlock), so explore.py is stopped by a timeout. The real-drone experiments cannot be reproduced."
fixes: build the authors' Aerostack2 fork at a pinned commit; install the undeclared ros-humble-backward-ros; colcon --symlink-install (as2_python_api subpackages not installed otherwise); LD_LIBRARY_PATH for the FetchContent dynamic_trajectory_generator; launch spawn.launch.py separately (spawn and /clock commented out of launch_simulation.py); add a Gazebo multi-ranger model and a static TF for the scan frame; turn off the Gazebo tf_pose bridges (second parent for base_link); use_sim_time and safety_distance 0.4 in a sim copy of exploration.yaml; wait for platform/info before explore.py; timeout -k for explore.py
image_size: 5.15 GB
build_minutes: 12
work_minutes: 110
date: "2026-12-12"
---

## Summary

The repository holds only launch scripts, configs, the mission script (`explore.py`) and the evaluator (`scripts/evaluate.py`) for real Crazyflie nano-drones (Crazyradio plus motion capture). The method lives in the authors' Aerostack2 fork (`pariaspe/aerostack2-mininal-sensing-exploration`, branch `motion-planning-devel`, package `as2_path_planning`). That package has the scan-to-grid node, the merging map server, the frontier allocator, the A* path planner, the per-drone explorer and the drone-drone safeguard.

The hardware is not available, so the replication builds the fork at a pinned commit and replaces the hardware with Aerostack2's own Ignition Gazebo platform. Each `quadrotor_base` drone carries a 4-beam "multi-ranger" sensor (5 samples from -pi to pi, 4 m range). This is the same LaserScan layout that `as2_platform_crazyflie` publishes from the real Multi-ranger deck. The drones fly in a walled 7x7 m arena with boxes, cylinders and a partition. The full method and the authors' own mission and evaluator scripts run headless and cooperatively: the merged map grows, frontiers are allocated, A* paths are flown and the evaluator logs the explored area.

The result is `partial` for three reasons:
- The paper's experiments are on real drones, and the simulation set-up was built for this replication.
- The explorers never end exploration by themselves: a frontier-allocation deadlock occurs once the remaining frontiers are allocated to other drones, so the demo is time-bounded.
- Coverage varies between runs (27-39 m2 of 49 m2).

## Repository

- `launch_as2.bash` -> `tmuxinator/aerostack2.yml`: crazyflie platform, mocap/flow estimator, PID speed controller, motion behaviors, exploration nodes, rviz, evaluator.
- `explore.py`: `DroneInterface` for cf0..cf2. It drops unconnected drones, then offboard, arm, takeoff to 1 m, `/evaluator/start`, calls `<ns>/start_exploration` on each drone, waits, then lands.
- `config/exploration.yaml`: 80x80 cells at 0.1 m, max range 2 m, safety 0.25 m, 0.75 m/s, drone-drone safety 1 m.
- `scripts/evaluate.py`: explored area and path lengths from `/map_server/map_filtered` and `/eval/*`, saved to a rosbag.
- No Dockerfile, no simulation launch, no data. `kill.bash` mentions a `gazebo` tmux session, so the authors did use Gazebo, but that set-up is not in the repository.

## Steps

1. Read the repository and the fork (`as2_path_planning`, `as2_platform_ign_gazebo`, `as2_ign_gazebo_assets`). `payload.py` already lists a `multi_ranger` lidar type, but no such model exists.
2. `Dockerfile`: `osrf/ros:humble-desktop` plus `ros-humble-ros-gz` (Fortress), mocap4r2 msgs and grid_map. Clones the fork at commit `9c6311f`, runs `rosdep`, then `colcon build`. The crazyflie platform is skipped with COLCON_IGNORE (hardware only).
   - Build 1: `as2_path_planning` CMake error `Could not find ... "backward_ros"` (`find_package` without a `package.xml` dependency). Fixed by installing `ros-humble-backward-ros` in its own layer.
   - Build 2: OK (21 packages, 3 min).
3. First runs:
   - `AMENT_TRACE_SETUP_FILES: unbound variable`: removed `set -u`.
   - `ModuleNotFoundError: No module named 'as2_python_api.shared_data'`: the fork's `setup.py` lists only the top package. Rebuilt with `--symlink-install`, as the upstream README does.
   - Behaviors: `libdynamic_trajectory_generator.so: cannot open shared object file`: added the FetchContent build dirs to `LD_LIBRARY_PATH`.
   - `cf0 not connected, removing from list` for all drones: no `/clock`, because in this fork `launch_simulation.py` has the spawning and the world bridges commented out. Added a separate `spawn.launch.py use_sim_time:=true`.
4. The drones then took off, but `laserscan_to_occupancy_grid` crashed with `tf2::ConnectivityException ... 'earth' and 'cf0/lidar/multi_ranger/gpu_ray' ... two or more unconnected trees`. Added a static TF from `<ns>/base_link` to the scan frame. It still failed: the Gazebo `tf_pose`/`tf_pose_static` bridges publish `cf0 -> cf0/base_link` (and the sensor chain) on `/tf`. That gives `base_link` a second parent that is not connected to `earth`. The two bridges are now turned off with a `sed` on the cloned fork. Ground truth still comes from the separate ground_truth bridge.
5. Exploration ran (`Navigation started` -> `Follow Path succeeded`). The first world was too cluttered for a 2 m range with 4 beams: frontiers between obstacles were shorter than `frontier_min_area`, and exploration stopped at 25.8 m2. Made the world sparser (2 boxes, 2 cylinders, 1 partition).
6. Next run: 39 m2 and 16 m flown, but two drones hit the partition and stayed in FollowPath for ever. `quadrotor_base` is 0.47 m wide, against the Crazyflie's ~0.1 m. Raised `safety_distance` to 0.4 in the sim config. Also, `explore.py` ignores SIGTERM while it waits for futures, so it now runs under `timeout -k 10`.
7. Some runs lost a drone to the `connected` check in `explore.py`: `platform/info` was not published yet under load. The script now waits until every `/<ns>/platform/info` is received (up to 180 s).
8. Found that `FrontierAllocator` never releases `allocated_frontiers_`. When the only frontiers left are those already allocated, every explorer gets "No frontiers available" every 5 s and loops for ever, so `explore.py` never lands. The demo is therefore time-bounded (180 s; coverage plateaus after 60-90 s). PASS requires at least 25 m2 explored and every drone flying more than 1 m.

Full runs (3 drones): 25.8 m2 (first world), 39.1, 34.6 (2 drones; one dropped by the race), 35.7 (1 drone), 27.4, 36.6 m2.

## Result

Final run (`docker run ... :demo`, 3 drones, GPU used for gpu_ray rendering):

```
[demo] platforms publishing info after 5 s
[demo] running explore.py (authors' mission: offboard, arm, takeoff 1 m, explore, land)
[explore] [INFO] [rclpy]: Taking off
[explore] [INFO] [rclpy]: Starting evaluator
[explore] [INFO] [rclpy]: Exploring
[evaluator] [INFO] [evaluator]: [94.0] Explored 36.56 m2 (57.12%) paths={'cf0': 11.24, 'cf2': 16.53, 'cf1': 9.94})
[explorer] [ERROR] [cf2.explorer]: No frontiers available.
[demo] explore.py exit code: 137 (timeout)
[demo] merged map: explored 36.62 m2 (57.2% of 8x8 m grid), free 35.40 m2, occupied 0.60 m2
[demo] path lengths [m]: cf0=7.8, cf1=6.5, cf2=11.7
[demo] min multi-ranger distance in flight [m]: cf0=0.30, cf1=0.66, cf2=0.47
[demo] RESULT: PASS (threshold 25.0 m2 explored and every drone flew >1 m)
```

The arena interior is 49 m2, so 36.6 m2 is about 75% coverage. The merged map and trajectories are saved as `demo_out/demo_map.png`. The paths in the evaluator line come from `explore.py`, which integrates |vx|+|vy|. The monitor's path lengths are Euclidean, which is why the two sets of numbers differ.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/pariaspe__minimal_sensing_exploration.git
cd pariaspe__minimal_sensing_exploration
docker build --progress=plain -t osrr/pariaspe__minimal_sensing_exploration:demo .
mkdir -p demo_out
docker run --rm --name osrr_mse --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all -e ROS_DOMAIN_ID=7 \
  -v $PWD/demo_out:/root/minimal_sensing_exploration/demo_out \
  osrr/pariaspe__minimal_sensing_exploration:demo
```

Options: `-e DEMO_TIMEOUT=300`, `-e MIN_EXPLORED=30`, `-e DRONES="cf0 cf1"`. `-e DEMO_HOLD=1` keeps the stack running so you can inspect it with `docker exec`. Per-node logs go to `demo_out/logs/`.

## Limitations / notes

- The paper's experiments use real Crazyflies (radio, mocap or flow deck), and those cannot be reproduced. The simulation is a replication-built stand-in: Aerostack2 `quadrotor_base` instead of the Crazyflie model, a gpu_ray multi-ranger surrogate, ground-truth state estimation, a custom world and `safety_distance` 0.4 instead of 0.25. The paper's numbers (coverage and time per arena) were not compared.
- Frontier-allocation deadlock: `FrontierAllocator::allocated_frontiers_` is never cleared, so explorers can loop on "No frontiers available" and `explore.py` never lands. This happened in every run. The demo stops `explore.py` after `DEMO_TIMEOUT`.
- Results vary between runs (27-39 m2), depending on timing and load (the host was shared). The PASS threshold of 25 m2 is deliberately below the observed range.
- `explore.py` checks `connected` immediately after creating the interfaces. This race is avoided by waiting for `platform/info` first.
- GPU is used for Gazebo's gpu_ray sensor (EGL, headless server). A CPU-only path through Mesa software rendering was not tried.
- Fork changes are applied at build time only (`sed` on the clone). No tracked file of this repository was modified.
