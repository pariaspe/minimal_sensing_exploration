# Replication image for "Exploring Unstructured Environments Using Minimal Sensing
# on Cooperative Nano-Drones" (RAL 2024, pariaspe/minimal_sensing_exploration).
#
# The upstream repo only holds launch/config scripts for REAL Crazyflies (radio +
# mocap). The method (scan->grid, map server, frontier allocator, A* planner,
# explorer, safeguard) lives in the authors' Aerostack2 fork
# (pariaspe/aerostack2-mininal-sensing-exploration, branch motion-planning-devel),
# built here at a pinned commit. Hardware is replaced by Aerostack2's Ignition
# Gazebo (Fortress) platform: N quadrotors, each carrying a 4-beam "multi-ranger"
# (front/left/back/right, 4 m, like the Crazyflie Multi-ranger deck) in an
# 7x7 m walled arena with obstacles (docker/sim/).
#
# Build:
#   docker build --progress=plain -t osrr/pariaspe__minimal_sensing_exploration:demo .
# Run (headless, self-terminating; prints "[demo] RESULT: PASS|FAIL"):
#   docker run --rm --name osrr_mse --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all \
#     -e ROS_DOMAIN_ID=7 osrr/pariaspe__minimal_sensing_exploration:demo
# Options (env): DRONES="cf0 cf1 cf2" (default), DEMO_TIMEOUT=180 [s], MIN_EXPLORED=25 [m2 known],
#   DEMO_HOLD=1 (keep stack running for debugging). Mount -v $PWD/demo_out:/root/minimal_sensing_exploration/demo_out
#   to keep per-node logs, demo_map.png and demo_summary.json.
FROM osrf/ros:humble-desktop

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]

RUN apt-get update && apt-get install -y --no-install-recommends \
      git python3-pip python3-colcon-common-extensions python3-rosdep \
      ros-humble-ros-gz ros-humble-mocap4r2-msgs ros-humble-grid-map \
      python3-jinja2 python3-pydantic python3-matplotlib xvfb \
      libeigen3-dev libbenchmark-dev libgoogle-glog-dev libnlopt-cxx-dev \
    && rm -rf /var/lib/apt/lists/*

# Authors' Aerostack2 fork, pinned
ARG AS2_COMMIT=9c6311f1a2b712014da7b34a01e10ea1abb7c651
WORKDIR /root/aerostack2_ws/src
# OSRR patch below: the Gazebo pose bridges publish a second, earth-disconnected parent
# ("<ns>" model frame) for <ns>/base_link on /tf; disable them so the TF tree stays a tree.
RUN git clone https://github.com/pariaspe/aerostack2-mininal-sensing-exploration.git aerostack2 \
    && cd aerostack2 && git checkout ${AS2_COMMIT} \
    && touch as2_aerial_platforms/as2_platform_crazyflie/COLCON_IGNORE \
    && sed -i -e 's/^\( *\)ign_bridges.tf_pose(self.model_name),/\1# ign_bridges.tf_pose(self.model_name),  # OSRR: disabled/' \
              -e 's/^\( *\)ign_bridges.tf_pose_static(self.model_name),/\1# ign_bridges.tf_pose_static(self.model_name),  # OSRR: disabled/' \
       as2_simulation_assets/as2_ign_gazebo_assets/src/ign_assets/models/drone.py \
    && grep -n "OSRR: disabled" as2_simulation_assets/as2_ign_gazebo_assets/src/ign_assets/models/drone.py

WORKDIR /root/aerostack2_ws
RUN apt-get update && (rosdep update --rosdistro humble || true) \
    && rosdep install -y -r -q --from-paths src --ignore-src --rosdistro humble \
         --skip-keys "crazyflie_cpp" \
    && rm -rf /var/lib/apt/lists/*

# undeclared dependency of as2_path_planning (find_package(backward_ros) not in package.xml)
RUN apt-get update && apt-get install -y --no-install-recommends ros-humble-backward-ros \
    && rm -rf /var/lib/apt/lists/*

# --symlink-install as in the upstream README: as2_python_api setup.py only lists the top package,
# subpackages (shared_data, behavior_actions, ...) are importable only via the symlinked source tree
RUN source /opt/ros/humble/setup.bash \
    && colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
         --parallel-workers 8 --event-handlers console_cohesion+

# This repository (launch configs, evaluator) + replication helpers
COPY . /root/minimal_sensing_exploration
WORKDIR /root/minimal_sensing_exploration
ENV AEROSTACK2_PATH=/root/aerostack2_ws/src/aerostack2 \
    IGN_GAZEBO_RESOURCE_PATH=/root/minimal_sensing_exploration/docker/sim/models:/root/minimal_sensing_exploration/docker/sim/worlds \
    GZ_SIM_RESOURCE_PATH=/root/minimal_sensing_exploration/docker/sim/models:/root/minimal_sensing_exploration/docker/sim/worlds \
    RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    LD_LIBRARY_PATH=/root/aerostack2_ws/build/as2_behaviors_trajectory_generation/_deps/dynamic_trajectory_generator-build:/root/aerostack2_ws/build/as2_behaviors_trajectory_generation/_deps/dynamic_trajectory_generator-build/subpackages/mav_trajectory_generation

CMD ["bash", "/root/minimal_sensing_exploration/docker/demo/run_demo.bash"]
