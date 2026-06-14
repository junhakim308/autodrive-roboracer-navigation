# AutoDRIVE RoboRacer Navigation

ROS 2 navigation and benchmarking tools for the AutoDRIVE RoboRacer simulator.

This package provides waypoint recording, waypoint following, a ghost opponent,
and an overtaking benchmark that can run either MPPI or MPCC-style local
planning behind the same state-machine interface.

## Features

- AutoDRIVE-native command and odometry topics
- waypoint recording, smoothing, editing, and visualization tools
- standalone pure pursuit waypoint follower
- ghost opponent node for repeatable overtaking tests
- MPPI and MPCC planner selection through a launch argument
- benchmark monitor with JSON and CSV result output
- optional wall-boundary and rollout visualization in RViz

## Requirements

- ROS 2 Humble
- AutoDRIVE RoboRacer simulator and API bridge
- Python packages: `numpy`, `PyYAML`, and `casadi`

The package uses the AutoDRIVE vehicle topics directly:

```text
/autodrive/roboracer_1/odom
/autodrive/roboracer_1/throttle_command
/autodrive/roboracer_1/steering_command
```

## Build

Place this package in a ROS 2 workspace and build it with `colcon`:

```bash
cd ~/autodrive_roboracer_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select autodrive_roboracer_navigation
source install/setup.bash
```

## Waypoint Workflow

Start the simulator and API bridge first. Then record a clean manual lap:

```bash
ros2 launch autodrive_roboracer_navigation record_waypoints.launch.py \
  output_csv:=src/autodrive_roboracer_navigation/waypoints/practice_manual_raw.csv
```

Smooth and resample the recorded path:

```bash
ros2 launch autodrive_roboracer_navigation smooth_waypoints.launch.py \
  input:=src/autodrive_roboracer_navigation/waypoints/practice_manual_raw.csv \
  output:=src/autodrive_roboracer_navigation/waypoints/practice_centerline.csv
```

The repository includes a prepared practice-track centerline at:

```text
waypoints/practice_centerline.csv
```

## Standalone Pure Pursuit

Run centerline following without the overtaking stack:

```bash
ros2 launch autodrive_roboracer_navigation follow_waypoints.launch.py \
  waypoint_csv:=src/autodrive_roboracer_navigation/waypoints/practice_centerline.csv \
  target_throttle:=0.12 \
  lookahead_distance:=1.2 \
  steering_gain:=1.0
```

This mode is useful as a baseline for normal driving stability before enabling
the ghost opponent and planner stack.

## Ghost Overtaking Benchmark

Run the benchmark with MPPI:

```bash
ros2 launch autodrive_roboracer_navigation ghost_overtake_benchmark.launch.py \
  planner_type:=mppi \
  duration_sec:=600.0 \
  rviz:=false \
  visualize_rollouts:=false \
  visualize_walls:=false \
  results_dir:=results/overtake_benchmark
```

Run the same benchmark with MPCC:

```bash
ros2 launch autodrive_roboracer_navigation ghost_overtake_benchmark.launch.py \
  planner_type:=mpcc \
  duration_sec:=600.0 \
  rviz:=false \
  visualize_rollouts:=false \
  visualize_walls:=false \
  results_dir:=results/overtake_benchmark
```

Each run writes a summary JSON and a timeseries CSV under:

```text
results/overtake_benchmark/<planner_type>/
```

Useful benchmark fields include:

- `overtakes`
- `ghost_collisions`
- `near_misses`
- `wall_respawn_events`
- `progress_m`
- `mean_progress_speed_mps`
- `min_ego_ghost_distance_m`
- `mean_planner_latency_ms`

## Compare Results

Use the comparison helper on two or more result JSON files:

```bash
python3 tools/compare_overtake_results.py \
  results/overtake_benchmark/mppi/<run>.json \
  results/overtake_benchmark/mpcc/<run>.json
```

For long comparisons, use the same duration and simulator start conditions for
both planners. The intended workflow is to keep the normal driving and
overtake state machine fixed, then compare MPPI and MPCC as interchangeable
planner modules.

## Repository Layout

```text
autodrive_roboracer_navigation/  Python nodes and shared planner logic
launch/                         ROS 2 launch files
maps/                           practice-track map and wall-boundary assets
rviz/                           RViz configuration
test/                           unit tests
tools/                          result comparison and map-generation helpers
waypoints/                      practice-track waypoint CSVs
```

## Tests

Run the package tests from the package root:

```bash
python3 -m pytest -q test
```

Or run the package through `colcon`:

```bash
colcon test --packages-select autodrive_roboracer_navigation
```
