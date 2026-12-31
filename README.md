<h1 align="center">Predictive Dynamic Navigation</h1>

<p align="center">
  Benchmark how a mobile robot navigates corridors, intersections and moving obstacles with Nav2.
</p>

<p align="center">
  <a href="#build-and-test"><img alt="C++ 17" src="https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&amp;logoColor=white"></a>
  <a href="#build-and-test"><img alt="ROS 2 Jazzy" src="https://img.shields.io/badge/ROS%202-Jazzy-6554C0?logo=ros&amp;logoColor=white"></a>
  <a href="#build-and-test"><img alt="Ubuntu 24.04" src="https://img.shields.io/badge/Ubuntu-24.04-E95420?logo=ubuntu&amp;logoColor=white"></a>
  <a href="#run"><img alt="Gazebo Harmonic" src="https://img.shields.io/badge/Gazebo-Harmonic-E59400"></a>
  <a href="#architecture"><img alt="Nav2 MPPI" src="https://img.shields.io/badge/Nav2-MPPI-087F8C"></a>
  <a href="docs/verification.md"><img alt="Local tests: 36 passed" src="https://img.shields.io/badge/local%20tests-36%20passed-2EA44F"></a>
</p>

<p align="center">
  <a href="#build-and-test"><strong>Quickstart</strong></a> ·
  <a href="docs/experiments.md">Experiments</a> ·
  <a href="#architecture">Architecture</a> ·
  <a href="docs/verification.md">Verification</a> ·
  <a href="docs/assessment.md">Technical assessment</a>
</p>

The `predictive_nav_bench` package pairs the TurtleBot3 Waffle with standard Nav2 MPPI in Gazebo. Run five seeded scenarios covering static obstacles, crossings, head-on encounters, multiple movers and obstacles emerging from behind shelves. Compare success and collision rates, clearance, completion time, path length, controller latency and recoveries.

[Stage 1 results and reproduction commands](docs/stage1.md) cover the frozen standard MPPI configuration, braking tests and archived Gazebo incidents. The Gazebo workstation sweep produced 10 valid trials, 6 successes and 4 collisions. Both head-on and both multiple-mover trials ended in envelope overlap. Tracking and motion prediction remain future work.

## Build and test

Use Ubuntu 24.04 with ROS 2 Jazzy and Gazebo Harmonic. Start in a shell without another workspace overlay. The dependency check is read-only. The installed ROS packages supply the model, navigation, bridge and state estimation. The C++ evaluator uses Gazebo Transport and nlohmann JSON for simulator access and run records.

```bash
cd ~/predictive-nav2
source /opt/ros/jazzy/setup.bash
rosdep check --from-paths src --ignore-src --rosdistro jazzy
MAKEFLAGS=-j2 colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
colcon test --return-code-on-test-failure
colcon test-result --verbose
```

If only the JSON headers are missing, install them with `sudo apt install nlohmann-json3-dev`. They are present on the tested installation.

## Run

Use an unused ROS domain and Gazebo partition, with one trial at a time. The headless server still needs EGL rendering for the simulated LiDAR. For a graphical session append `headless:=false rviz:=true`.

```bash
export ROS_LOG_DIR="$PWD/log/ros"
export ROS_DOMAIN_ID=73 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION=predictive_nav_dev
ros2 launch predictive_nav_bench baseline.launch.py scenario:=static seed:=42 output:=runs/smoke
ros2 launch predictive_nav_bench baseline.launch.py scenario:=crossing seed:=42 output:=runs/smoke
ros2 run predictive_nav_bench report.py runs/smoke
```

A measured launch sends one goal and exits. Check each `result.json` even if the launch command exits successfully. Use a fresh output directory to repeat a seed. To execute all five development cases for two seeds, run

```bash
suite="runs/dev-$(date -u +%Y%m%dT%H%M%SZ)"
ros2 run predictive_nav_bench run_suite.sh "$suite" 42 43
ros2 run predictive_nav_bench report.py "$suite"
```

The runner records the schedule before launching. A completed navigation failure counts toward the benchmark. Missing results and process failures produce a nonzero suite exit after the remaining trials run. The report retains valid measurements even when shutdown fails.

The [workstation checks](docs/verification.md) cover SLAM, live topics and graphical debugging. The [experiment protocol](docs/experiments.md) lists arguments, result fields, tolerances and limitations.

## Architecture

- The Python launch file expands the installed Nav2 sandbox and Waffle Xacros, replaces the room geometry and omits the unused depth sensor. Gazebo supplies differential-drive physics, wheel odometry, IMU, 360-degree LiDAR, movable cylinders and scene poses.
- The one-way bridge exposes scans, IMU, joint states, wheel odometry and simulation time. Only the final velocity command enters the robot. The planar Robot Localization EKF combines wheel forward velocity, the lateral nonholonomic constraint and IMU yaw rate. It owns `odom → base_footprint` and publishes `/odom`. The URDF supplies the sensor tree. Gazebo TF is excluded.
- AMCL localizes against a static floor plan with a configured initial pose. SLAM Toolbox is available separately for mapping. Exactly one supplies `map → odom`.
- Nav2 brings up NavFn, the global static, obstacle and inflation layers, a rolling voxel and inflation costmap, differential-drive MPPI and the standard replanning and recovery tree. Velocity smoothing feeds Collision Monitor before `/cmd_vel`.
- The C++ evaluator reads Gazebo poses directly, commands obstacle motion and records action outcomes. A controller plugin forwards the Nav2 interface to the installed MPPI implementation and times its velocity computation. Interactive mode loads MPPI directly. No simulator pose topic is bridged to ROS.
