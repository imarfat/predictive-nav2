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
  <a href="#read-a-forecast">Read a forecast</a> ·
  <a href="#packages">Packages</a> ·
  <a href="examples">Examples</a>
</p>

<p align="justify">
  <strong>Predictive Dynamic Navigation</strong> helps Nav2's MPPI controller anticipate and avoid moving obstacles. It uses 2D LiDAR to track obstacles, estimate their footprints and predict their future positions. At each time step, the predictive critic scores candidate robot trajectories against the corresponding obstacle predictions, accounting for uncertainty so MPPI can choose when to pass or yield.
</p>

![Three navigation replays showing a sudden turn, mixed traffic and overtaking.](assets/navigation.gif)

*Three Gazebo trials replayed at 4× speed from recorded positions. The solid blue line traces the robot’s path. Dashed orange lines trace the moving obstacles.*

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

Your robot must publish `sensor_msgs/msg/LaserScan` and provide TF from the LiDAR frame to a continuous fixed frame such as `odom` at each scan timestamp.

Use the [launch file](examples/track_and_predict.launch.py) to start tracking and prediction together. Set `scan` to your LiDAR topic. If your system uses `/clock`, add `use_sim_time:=true`.

```bash
ros2 launch ./examples/track_and_predict.launch.py \
  scan:=/front/scan \
  tracking_frame:=odom
```

In RViz, set **Fixed Frame** to your tracking frame and add **MarkerArray** displays for `/tracking_markers` and `/prediction_markers`. If RViz can't find `odom`, check that your localization system publishes the transform chain to the LiDAR frame.

## Nav2 Integration

Add `PredictiveRiskCritic` to the existing MPPI `critics` list and configure it under the same controller. The [integration guide](src/predictive_nav_mppi/README.md#integration) includes a YAML example, parameter definitions and the sensing requirements for optional retreat manoeuvres.

Restart Nav2 with the workspace sourced. Check that the predictor and controller use the same clock, forecast interval and horizon. The default forecast covers 56 steps at 50 ms per step.

> [!IMPORTANT]
> Keep the existing costmap critics and Collision Monitor enabled. The predictive critic influences trajectory selection and cannot guarantee clearance.

## Gazebo Demo

Watch a moving obstacle cross the robot's path while Nav2 drives the robot through an aisle. The demo uses Gazebo Harmonic, RViz and Nav2 MPPI with the predictive critic and Collision Monitor.

Use Ubuntu 24.04 with ROS 2 Jazzy Desktop, colcon and an initialized rosdep. The simulated LiDAR requires EGL support. Run these steps in one terminal.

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

## Read a forecast

The [Python example](examples/read_forecasts.py) prints the final predicted position of each obstacle in the first nonempty forecast. While the demo runs, open another terminal in the repository root and use the demo's ROS domain.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash

ROS_DOMAIN_ID=87 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  python3 examples/read_forecasts.py
```

For your own robot, run `python3 examples/read_forecasts.py` in the same ROS environment as the predictor.

For example, this obstacle is expected to reach (4.60, 1.82) metres in the `odom` frame after 2.8 seconds.

```text
Obstacle 2 (observed, age 0.00 s) at +2.80 s in odom (4.60, 1.82) m
```

Each [forecast](src/predictive_nav_msgs/msg/ObstaclePredictionArray.msg) contains 56 [samples](src/predictive_nav_msgs/msg/PredictionSample.msg) per obstacle by default. The first is 50 ms after `header.stamp`. Each sample carries an absolute timestamp and a center in `header.frame_id`.

- **Observation age** is the time from `last_observation` to `header.stamp`. The tracker can advance its state to `source_stamp` without a new detection.
- **Footprint** is a disc with the [obstacle's radius](src/predictive_nav_msgs/msg/ObstaclePrediction.msg) in metres. The 2×2 covariance describes uncertainty in the center only.

> [!IMPORTANT]
> An empty forecast doesn't guarantee a clear path. New tracks take time to confirm, long occlusions can break track identity, and abrupt turns can take an obstacle outside its predicted region.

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
