<h1 align="center">Predictive Dynamic Navigation</h1>

<p align="center">
  Predictive obstacle avoidance for mobile robots using ROS 2 Nav2.
</p>

<p align="center">
  <a href="#quickstart"><img alt="C++ 17" src="https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&amp;logoColor=white"></a>
  <a href="#quickstart"><img alt="ROS 2 Jazzy" src="https://img.shields.io/badge/ROS%202-Jazzy-6554C0?logo=ros&amp;logoColor=white"></a>
  <a href="#quickstart"><img alt="Ubuntu 24.04" src="https://img.shields.io/badge/Ubuntu-24.04-E95420?logo=ubuntu&amp;logoColor=white"></a>
  <a href="#gazebo-demo"><img alt="Gazebo Harmonic" src="https://img.shields.io/badge/Gazebo-Harmonic-E59400"></a>
  <a href="https://github.com/imarfat/predictive-nav2/actions/workflows/tests.yml"><img alt="Tests" src="https://github.com/imarfat/predictive-nav2/actions/workflows/tests.yml/badge.svg?branch=main"></a>
</p>

<p align="center">
  <a href="#quickstart">Quickstart</a> ·
  <a href="#gazebo-demo">Gazebo demo</a> ·
  <a href="#read-a-forecast">Read a forecast</a> ·
  <a href="#packages">Packages</a> ·
  <a href="examples">Examples</a>
</p>

**Predictive Dynamic Navigation** is a collection of ROS 2 packages for tracking moving obstacles and predicting their motion in Nav2 applications.

The tracker estimates obstacle positions, velocities and footprints from 2D LiDAR scans and timestamped transforms. The predictor publishes future positions and their uncertainty using the same planning horizon and time step as Nav2's MPPI controller.

> [!NOTE]
> The packages publish forecasts alongside Nav2. Standard MPPI does not use them to steer or brake the robot. Keep your existing collision protection enabled.

## Quickstart

To run on your robot, you'll need ROS 2 Jazzy on Ubuntu 24.04, colcon and an initialized rosdep. To try the system without a robot, follow the [Gazebo demo](#gazebo-demo) instead.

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
  --ignore-src --rosdistro jazzy -y
```

**3. Build and source the packages**

```bash
colcon build \
  --packages-up-to predictive_nav_tracking predictive_nav_prediction \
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

## Gazebo demo

Watch a moving obstacle cross the robot's path while Nav2 drives the robot through an aisle. The demo uses Gazebo Harmonic, RViz and the standard Nav2 MPPI controller with Collision Monitor.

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
| [predictive_nav_msgs](src/predictive_nav_msgs/msg) | ROS 2 message definitions for tracks and forecasts. |
| [predictive_nav_bench](src/predictive_nav_bench) | Gazebo scenarios and the Nav2 demo. |

## Testing

<details>
<summary>Run the tests</summary>

After the Gazebo demo build, run these checks from the sourced workspace. The Python tests use pytest, NumPy, SciPy and PyYAML.

```bash
colcon test --return-code-on-test-failure
colcon test-result --verbose

python3 -m pytest -q tools/tracking tools/prediction
```

</details>
