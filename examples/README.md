# Examples

## Read a forecast

The [Python example](read_forecasts.py) prints the final predicted position of each obstacle in the first nonempty forecast. While the [Gazebo Demo](../README.md#gazebo-demo) runs, open another terminal in the repository root and use the demo's ROS domain.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash

ROS_DOMAIN_ID=87 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  python3 examples/read_forecasts.py
```

For your own robot, follow the [Quick Start](../README.md#quick-start) and run `python3 examples/read_forecasts.py` in the same ROS environment as the predictor.

For example, this obstacle is expected to reach (4.60, 1.82) metres in the `odom` frame after 2.8 seconds.

```text
Obstacle 2 (observed, age 0.00 s) at +2.80 s in odom (4.60, 1.82) m
```

Each [forecast](../src/predictive_nav_msgs/msg/ObstaclePredictionArray.msg) contains 56 [samples](../src/predictive_nav_msgs/msg/PredictionSample.msg) per obstacle by default. The first is 50 ms after `header.stamp`. Each sample carries an absolute timestamp and a center in `header.frame_id`.

- **Observation age** is the time from `last_observation` to `header.stamp`. The tracker can advance its state to `source_stamp` without a new detection.
- **Footprint** is a disc with the [obstacle's radius](../src/predictive_nav_msgs/msg/ObstaclePrediction.msg) in metres. The 2×2 covariance describes uncertainty in the center only.

> [!IMPORTANT]
> An empty forecast doesn't guarantee a clear path. New tracks take time to confirm, long occlusions can break track identity, and abrupt turns can take an obstacle outside its predicted region.
