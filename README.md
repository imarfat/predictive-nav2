<h1 align="center">Predictive Dynamic Navigation</h1>

<p align="center">
  Predictive obstacle avoidance for autonomous mobile robots with ROS 2 and Nav2.
</p>

<p align="center">
  <a href="https://en.cppreference.com/w/cpp/17.html"><img alt="C++ 17" src="https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&amp;logoColor=white"></a>
  <a href="https://docs.python.org/3.12/"><img alt="Python 3.12" src="https://img.shields.io/badge/Python-3.12-3776AB?logo=python&amp;logoColor=white"></a>
  <a href="https://docs.ros.org/en/jazzy/"><img alt="ROS 2 Jazzy" src="https://img.shields.io/badge/ROS%202-Jazzy-6554C0?logo=ros&amp;logoColor=white"></a>
  <a href="https://releases.ubuntu.com/24.04/"><img alt="Ubuntu 24.04" src="https://img.shields.io/badge/Ubuntu-24.04-E95420?logo=ubuntu&amp;logoColor=white"></a>
  <a href="https://gazebosim.org/docs/harmonic/"><img alt="Gazebo Harmonic" src="https://img.shields.io/badge/Gazebo-Harmonic-E59400"></a>
  <a href="https://github.com/imarfat/predictive-nav2/actions/workflows/tests.yml"><img alt="Tests" src="https://github.com/imarfat/predictive-nav2/actions/workflows/tests.yml/badge.svg?branch=main"></a>
</p>

<p align="center">
  <a href="#quick-start">Quick Start</a> ·
  <a href="#nav2-integration">Nav2 Integration</a> ·
  <a href="#gazebo-demo">Gazebo Demo</a> ·
  <a href="#packages">Packages</a> ·
  <a href="examples">Examples</a>
</p>

<p align="justify">
  <strong>Predictive Dynamic Navigation</strong> helps Nav2's MPPI controller anticipate and avoid moving obstacles. It uses 2D LiDAR to track obstacles, estimate their footprints and predict their future positions. At each time step, the predictive critic scores candidate robot trajectories against the corresponding obstacle predictions, accounting for uncertainty so MPPI can choose when to pass or yield.
</p>

<p align="center">
  <img src="assets/navigation.gif" width="90%" alt="Three navigation replays showing a sudden turn, mixed traffic and overtaking.">
</p>

<p align="center">
  <em>Three sample Gazebo trials (sudden turn, mixed traffic &amp; overtaking) replayed at 4× speed from recorded positions.</em>
</p>

## Quick Start

To run on your robot, you'll need ROS 2 Jazzy on Ubuntu 24.04, colcon and an initialized rosdep.

To try the system without a robot, follow the [Gazebo Demo](#gazebo-demo) instead.

### Install

Run these steps in the same terminal. This setup runs without Gazebo.

**1. Set up the workspace**

```bash
git clone https://github.com/imarfat/predictive-nav2.git
cd predictive-nav2

source /opt/ros/jazzy/setup.bash
```

**2. Install dependencies**

```bash
rosdep install \
  --from-paths src/predictive_nav_msgs \
               src/predictive_nav_tracking \
               src/predictive_nav_prediction \
               src/predictive_nav_mppi \
  --ignore-src --rosdistro jazzy -y
```

**3. Build and source the packages**

```bash
colcon build \
  --packages-up-to predictive_nav_tracking \
                   predictive_nav_prediction \
                   predictive_nav_mppi \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF

source install/setup.bash
```

### Connect your robot

To start [tracking and prediction](launch/track_and_predict.launch.py), your robot must publish `sensor_msgs/msg/LaserScan` and provide a TF transform from the LiDAR frame to a continuous fixed frame such as `odom` at each scan timestamp. In the command below, replace `/front/scan` with your LiDAR topic and add `use_sim_time:=true` if your system uses `/clock`.

```bash
ros2 launch ./launch/track_and_predict.launch.py \
  scan:=/front/scan \
  tracking_frame:=odom
```

**Check the output in RViz**

Set **Fixed Frame** to your tracking frame and add two MarkerArray displays.

- `/tracking_markers` shows obstacle IDs and velocity arrows.
- `/prediction_markers` shows predicted paths, footprints and uncertainty regions.

If RViz can't find `odom`, check the TF chain between `odom` and the LiDAR frame.

## Nav2 Integration

Add `PredictiveRiskCritic` to your MPPI controller’s `critics` list and configure it under the same controller using the [YAML example and parameter guide](src/predictive_nav_mppi/README.md#integration). Before enabling retreat manoeuvres, check the [rear and side sensing requirements](src/predictive_nav_mppi/README.md#corridor-yielding). Match the predictor’s clock, time step and horizon to MPPI’s settings. The default forecast spans **2.8 seconds** (56 steps × 50 ms). Restart Nav2 with the workspace sourced.

> [!IMPORTANT]
> Keep the existing costmap critics and Collision Monitor enabled. The predictive critic influences trajectory selection and cannot guarantee clearance.

## Gazebo Demo

Watch in RViz as the robot encounters a moving obstacle crossing the aisle.

The demo runs Nav2 MPPI with the predictive critic and Collision Monitor enabled.

### Requirements

**Software** · Ubuntu 24.04, ROS 2 Jazzy Desktop, Gazebo Harmonic, colcon and an initialized rosdep<br>
**Graphics** · EGL support for the simulated LiDAR

### Run the demo

Run the following steps in one terminal.

**1. Set up the workspace**

```bash
git clone https://github.com/imarfat/predictive-nav2.git
cd predictive-nav2

source /opt/ros/jazzy/setup.bash
```

**2. Install dependencies**

```bash
rosdep install --from-paths src --ignore-src --rosdistro jazzy -y
```

**3. Build the workspace**

```bash
MAKEFLAGS=-j2 colcon build \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
```

**4. Launch the demo**

```bash
source install/setup.bash
ros2 launch ./launch/forecast.launch.py
```

The default scenario is `crossing`. To try an oncoming obstacle, append `scenario:=head_on` to the launch command.

RViz opens once the tracker can transform a scan. Watch the numbered obstacle as it crosses the aisle.

| In RViz | What it means |
| --- | --- |
| Number above the obstacle | Track ID. A `coast` label means the tracker is estimating motion between detections. |
| Cyan line and discs | The obstacle's predicted path and physical footprint at future times. |
| Violet ellipses | Nominal 95% confidence regions for the obstacle's center. |

## Packages

| Package | What it provides |
| --- | --- |
| [predictive_nav_tracking](src/predictive_nav_tracking) | Estimates obstacle states from scans and TF and publishes `tracked_obstacles`. |
| [predictive_nav_prediction](src/predictive_nav_prediction) | Converts tracks into forecasts on `predicted_obstacles`. |
| [predictive_nav_mppi](src/predictive_nav_mppi) | Scores MPPI trajectories against time-aligned obstacle forecasts. |
| [predictive_nav_msgs](src/predictive_nav_msgs/msg) | ROS 2 message definitions for tracks and forecasts. |
| [predictive_nav_bench](src/predictive_nav_bench) | Gazebo scenarios and the Nav2 demo. |

## Testing

<details>
<summary>Run the tests</summary>

After the Gazebo Demo build, run these checks from the sourced workspace. The Python tests use pytest, NumPy, SciPy and PyYAML.

```bash
colcon test --return-code-on-test-failure
colcon test-result --verbose

python3 -m pytest -q tools/tracking tools/prediction
python3 -m pytest -q tools/mppi
```

</details>
