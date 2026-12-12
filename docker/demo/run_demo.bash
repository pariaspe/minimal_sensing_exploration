#!/bin/bash
# Headless simulated replication of minimal_sensing_exploration:
# Ignition Gazebo (Fortress) + Aerostack2 fork + this repo's configs/scripts.
# Mirrors tmuxinator/aerostack2.yml, replacing as2_platform_crazyflie with
# as2_platform_ign_gazebo, the mocap estimator with ground_truth and
# use_sim_time:=true. Runs explore.py (the authors' mission script) and
# scripts/evaluate.py (the authors' evaluator), then prints a result line.
# (no set -u: ROS setup scripts use unset variables)
source /opt/ros/humble/setup.bash
source /root/aerostack2_ws/install/setup.bash
cd /root/minimal_sensing_exploration

DRONES=(${DRONES:-cf0 cf1 cf2})
DEMO_TIMEOUT=${DEMO_TIMEOUT:-180}
MIN_EXPLORED=${MIN_EXPLORED:-25}   # m2 known in merged map (arena interior 49 m2)
OUT=${OUT_DIR:-/root/minimal_sensing_exploration/demo_out}
LOGS=$OUT/logs
mkdir -p $LOGS rosbags; rm -f /tmp/demo_done
CFG=config
DCFG=docker/config
WORLD_JSON=$OUT/world.json
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-7}

# ---- world / drone spawn configuration ----
python3 - "$WORLD_JSON" "${DRONES[@]}" <<'PY'
import json, sys
spawn = [(-0.6, -0.6), (0.6, -0.6), (0.0, 0.6), (-0.6, -1.6), (0.6, -1.6)]
drones = [{"model_type": "quadrotor_base", "model_name": d,
           "xyz": [spawn[i][0], spawn[i][1], 0.2], "rpy": [0, 0, 0],
           "payload": [{"model_name": "lidar", "model_type": "multi_ranger",
                        "xyz": [0.0, 0.0, 0.1]}]}
          for i, d in enumerate(sys.argv[2:])]
json.dump({"world_name": "cluttered", "drones": drones}, open(sys.argv[1], "w"), indent=1)
PY

PIDS=()
bg() { local name=$1; shift; "$@" > $LOGS/$name.log 2>&1 & PIDS+=($!); }
cleanup() {
  for p in "${PIDS[@]}"; do kill -INT $p 2>/dev/null; done; sleep 3
  for p in "${PIDS[@]}"; do kill -9 $p 2>/dev/null; done
  pkill -9 -f "ign gazebo" 2>/dev/null; pkill -9 -f ruby 2>/dev/null; true
}
trap cleanup EXIT

echo "[demo] drones: ${DRONES[*]}  world: docker/sim/worlds/cluttered.sdf  timeout: ${DEMO_TIMEOUT}s"
bg gazebo ros2 launch as2_ign_gazebo_assets launch_simulation.py use_sim_time:=true \
    simulation_config_file:=$WORLD_JSON headless:=true
sleep 10
# in this Aerostack2 version, spawning + /clock bridge are a separate launch
bg spawn ros2 launch as2_ign_gazebo_assets spawn.launch.py use_sim_time:=true \
    simulation_config_file:=$WORLD_JSON
sleep 10

for d in "${DRONES[@]}"; do
  bg platform_$d ros2 launch as2_platform_ign_gazebo ign_gazebo_launch.py namespace:=$d \
      use_sim_time:=true simulation_config_file:=$WORLD_JSON
  bg estimator_$d ros2 launch as2_state_estimator state_estimator_launch.py namespace:=$d \
      use_sim_time:=true plugin_name:=ground_truth
  # the Gazebo LaserScan frame_id is the scoped sensor name; on the real Crazyflie the
  # scan is published in the drone frame. Attach it to base_link (mount at z=+0.1 m).
  bg lidar_tf_$d ros2 run tf2_ros static_transform_publisher --x 0 --y 0 --z 0.1 \
      --frame-id $d/base_link --child-frame-id $d/lidar/multi_ranger/gpu_ray \
      --ros-args -p use_sim_time:=true
  bg controller_$d ros2 launch as2_motion_controller controller_launch.py namespace:=$d \
      use_sim_time:=true plugin_name:=pid_speed_controller \
      motion_controller_config_file:=$CFG/motion_controller.yaml \
      plugin_config_file:=$CFG/motion_controller_plugin.yaml
  bg behaviors_$d ros2 launch as2_behaviors_motion composable_motion_behaviors.launch.py namespace:=$d \
      use_sim_time:=true follow_path_plugin_name:=follow_path_plugin_trajectory \
      go_to_plugin_name:=go_to_plugin_position takeoff_plugin_name:=takeoff_plugin_position \
      land_plugin_name:=land_plugin_speed
  bg trajgen_$d ros2 launch as2_behaviors_trajectory_generation composable_generate_polynomial_trajectory_behavior.launch.py \
      container:=behaviors namespace:=$d use_sim_time:=true
done
sleep 10

bg map_server ros2 launch as2_path_planning map_server.launch.py namespace:=map_server \
    use_sim_time:=true config_file:=$DCFG/exploration_sim.yaml
bg frontier_allocator ros2 launch as2_path_planning frontier_allocator.launch.py \
    use_sim_time:=true config_file:=$DCFG/exploration_sim.yaml
bg safeguard ros2 launch as2_path_planning safeguard.launch.py \
    use_sim_time:=true config_file:=$DCFG/exploration_sim.yaml
for d in "${DRONES[@]}"; do
  bg scan2grid_$d ros2 launch as2_path_planning laserscan_to_occupancy_grid.launch.py namespace:=$d \
      use_sim_time:=true config_file:=$DCFG/exploration_sim.yaml output_topic:=/map_server/input_occupancy_grid
  bg planner_$d ros2 launch as2_path_planning path_planner.launch.py namespace:=$d \
      use_sim_time:=true config_file:=$DCFG/exploration_sim.yaml
  bg explorer_$d ros2 launch as2_path_planning explorer.launch.py namespace:=$d \
      use_sim_time:=true config_file:=$DCFG/exploration_sim.yaml
done
bg evaluator python3 scripts/evaluate.py --use-sim-time -l demo_eval
sleep 10

echo "[demo] stack up; topics:"; ros2 topic list | grep -E "^/clock|lidar/scan|map_server/map_filtered|self_localization/pose" | sed 's/^/[demo]   /'
# explore.py drops drones whose platform/info was not received yet: wait (<=180 s) for all of them
t_wait=$SECONDS
for d in "${DRONES[@]}"; do
  until timeout 10 ros2 topic echo --once /$d/platform/info > /dev/null 2>&1; do
    (( SECONDS - t_wait > 180 )) && { echo "[demo]   $d platform/info NOT received"; break; }
  done
done
echo "[demo] platforms publishing info after $((SECONDS - t_wait)) s"
sleep 3
[ "${DEMO_HOLD:-0}" = "1" ] && { echo "[demo] DEMO_HOLD=1: stack left running for debugging"; sleep infinity; }
python3 docker/demo/monitor.py $((DEMO_TIMEOUT + 30)) $OUT/demo "${DRONES[@]}" > $LOGS/monitor.log 2>&1 &
MON=$!

echo "[demo] running explore.py (authors' mission: offboard, arm, takeoff 1 m, explore, land)"
timeout -k 10 $DEMO_TIMEOUT python3 explore.py 2>&1 | tee $LOGS/explore.log | sed 's/^/[explore] /'
EXPLORE_RC=${PIPESTATUS[0]}
touch /tmp/demo_done; wait $MON
cat $LOGS/monitor.log
grep -h "Explored" $LOGS/evaluator.log | tail -3 | sed 's/^/[evaluator] /'
grep -h -E "Exploration (ended|failed)|No frontiers|frontier" $LOGS/explorer_*.log | tail -6 | sed 's/^/[explorer] /'

python3 - "$OUT/demo_summary.json" "$MIN_EXPLORED" "$EXPLORE_RC" <<'PY'
import json, sys
try:
    s = json.load(open(sys.argv[1]))
except Exception:
    s = {}
thr, rc = float(sys.argv[2]), int(sys.argv[3])
area = s.get('explored_m2', 0.0)
paths = s.get('path_length_m', {})
flown = sum(1 for v in paths.values() if v > 1.0)
ok = area >= thr and flown == len(paths) > 0
print(f"[demo] explore.py exit code: {rc} ({'clean exit' if rc == 0 else 'timeout' if rc in (124, 137) else 'error'})")
print(f"[demo] merged map: explored {area:.2f} m2 ({s.get('explored_pct', 0):.1f}% of 8x8 m grid), "
      f"free {s.get('free_m2', 0):.2f} m2, occupied {s.get('occupied_m2', 0):.2f} m2")
print(f"[demo] path lengths [m]: " + ", ".join(f"{k}={v:.1f}" for k, v in paths.items()))
print(f"[demo] min multi-ranger distance in flight [m]: " +
      ", ".join(f"{k}={v:.2f}" for k, v in s.get('min_ranger_dist_m', {}).items()))
print(f"[demo] RESULT: {'PASS' if ok else 'FAIL'} (threshold {thr} m2 explored and every drone flew >1 m)")
PY
