# CMU AEDE (Autonomous Exploration Development Environment)

<img src="img/header.jpg" alt="Header" width="100%"/>

This repository is a ROS 2 workspace for ground robot autonomous exploration and navigation development.  
It includes simulation, local planning, terrain analysis, waypoint tools, and a GLEAM policy bridge for learned exploration.

## 1. Workspace Layout

- `src/vehicle_simulator`: robot simulator and world launch files
- `src/local_planner`: local planning and path following
- `src/terrain_analysis`, `src/terrain_analysis_ext`: traversability and terrain connectivity analysis
- `src/sensor_scan_generation`: sensor scan generation
- `src/visualization_tools`: RViz and runtime visualization tools
- `src/waypoint_*`: waypoint plugin and examples
- `src/loam_interface`: LOAM interface package

## 2. Prerequisites

Recommended environment:

- Ubuntu 24.04 (or compatible Linux)
- ROS 2 Jazzy
- `colcon`, `rosdep`, `rviz2`

Install dependencies (from workspace root):

```bash
source /opt/ros/jazzy/setup.bash
sudo rosdep init || true
rosdep update
rosdep install --from-paths src --ignore-src -r -y
```

## 3. Build

```bash
cd /home/lzz/autonomous_exploration_development_environment
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
```

After build:

```bash
source /opt/ros/jazzy/setup.bash
source /home/lzz/autonomous_exploration_development_environment/install/setup.bash
```

## 4. Launch Full System

Example (indoor):

```bash
ros2 launch vehicle_simulator system_indoor.launch
```

Other common worlds:

- `system_garage.launch`
- `system_forest.launch`
- `system_campus.launch`
- `system_tunnel.launch`
- `system_real_robot.launch`

## 5. GLEAM Policy Bridge (Optional)

A ROS2 bridge is included at:

- `src/visualization_tools/launch/gleam_policy_bridge.launch.py`
- `src/visualization_tools/scripts/gleam_policy_bridge.py`

It subscribes to:

- `/state_estimation`
- `/registered_scan`

It publishes:

- `/way_point`
- `/speed`
- `/runtime`

Run in a second terminal after simulator starts:

```bash
source /opt/ros/jazzy/setup.bash
source /home/lzz/autonomous_exploration_development_environment/install/setup.bash

ros2 launch visualization_tools gleam_policy_bridge.launch.py \
  ckpt_path:=/absolute/path/to/rl_model_xxx_steps.zip \
  gleam_repo:=/home/lzz/GLEAM \
  device:=cuda:0 \
  speed:=1.0 \
  publish_hz:=5.0 \
  waypoint_step_m:=2.0
```

## 6. Logs and Metrics

- ROS launch logs: `~/.ros/log/`
- Simulator metrics: `src/vehicle_simulator/log/metrics_*.txt`

Quick check:

```bash
LATEST=$(ls -1t src/vehicle_simulator/log/metrics_*.txt | head -n 1)
echo "$LATEST"
tail -n 1 "$LATEST"
```

## 7. Upstream

Original upstream project:

- https://github.com/HongbiaoZ/autonomous_exploration_development_environment

This repository contains local modifications for GLEAM-based policy integration and experiments.
