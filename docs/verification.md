# Verification

## Executed checks

Environment reported Ubuntu 24.04.5, Ryzen 7 6800H, ROS 2 Jazzy, Nav2 MPPI 1.3.14, nav2_minimal_tb3_sim 1.0.1 and Gazebo Sim 8.15.0. The dependency check passed and a Release colcon build completed. The two test suites contain five GoogleTest cases and eleven pytest cases. All passed. Colcon counts the two suite entries as well.

| Check | Observation |
| --- | --- |
| Scenario generation | All five SDF files passed `gz sdf -k`. The parser preserves the Gazebo-specific `gz_frame_id` extension with warnings. Repeating the crossing seed generated identical world, map, parameters and trial specification. Varying the seed changed the motion specification. |
| Robot frames and state estimation | The Waffle URDF parsed. A single-process ROS test sent synthetic wheel speed 0.30 m/s and IMU yaw rate 0.25 rad/s. Robot Localization returned 0.300001 m/s and 0.25 rad/s in one run. TF connected odom to both sensor frames and the laser x offset matched −0.064 m. The test uses wall time. |
| Planner and controller | The Nav2 map loader, InflationLayer, NavFn, SimpleGoalChecker, timing wrapper and stock MPPI ran together. The test propagated returned commands at 50 ms intervals using ideal planar kinematics on a fixed inflated grid. Both routes reached the checker without entering inscribed cells. |
| Metrics | Synthetic fixtures covered signed wall and mover separation, collision precedence, timeouts, goal misses, path length, timing statistics, recovery records, seeded initialization, aggregation and incomplete runs. |
| Headless launch | Both static and crossing launches encountered denied socket and interface enumeration operations. Gazebo Transport, the bridge and evaluation process exited during startup. No completed Gazebo trials were recorded. |

Representative plugin runs on the static floor plan follow. The second fixture uses the endpoints of the crossing case with the mover omitted.

| Fixture | NavFn poses | MPPI calls / timing messages | p95 wall time per call | Final x, y (m) |
| --- | ---: | ---: | ---: | ---: |
| Around shelving | 544 | 713 / 713 | 4.06 ms | 4.667, 2.834 |
| Straight aisle | 366 | 422 / 422 | 4.16 ms | 4.421, −0.001 |

These observations cover the plugin loop in isolation. They do not measure the full 20 Hz control cycle. There is no verified Gazebo real-time factor, live sensor accuracy, AMCL or SLAM performance, autonomous action outcome, moving-obstacle result or physical robot validation. The execution session exposed neither GPU render devices nor working simulator transport.

## Workstation checks

Build and source the workspace as described in the [README](../README.md). In every new terminal run

```bash
cd ~/predictive-nav2
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_LOG_DIR="$PWD/log/ros"
export ROS_DOMAIN_ID=73 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION=predictive_nav_dev
```

### Inspect sensors, localization and navigation

In terminal one start the static case without automatic goal dispatch.

```bash
ros2 launch predictive_nav_bench baseline.launch.py benchmark:=false \
  headless:=false rviz:=true output:=runs/inspect
```

In terminal two inspect the live graph. The rate commands stop after a short sample.

```bash
ros2 lifecycle get /amcl
ros2 lifecycle get /controller_server
ros2 lifecycle get /collision_monitor
ros2 topic info /cmd_vel --verbose
ros2 topic echo /map --once --field info --qos-durability transient_local
ros2 topic echo /scan --once --no-arr
ros2 topic echo /imu --once --field angular_velocity
ros2 topic echo /wheel/odom --once --field twist.twist
ros2 topic echo /odom --once --field twist.twist
timeout 5s ros2 run tf2_ros tf2_echo map base_scan
timeout 5s ros2 run tf2_ros tf2_echo odom imu_link
for topic in /scan /imu /wheel/odom /odom; do timeout 6s ros2 topic hz "$topic"; done
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  '{pose: {header: {frame_id: map}, pose: {position: {x: 4.6, y: 2.9}, orientation: {w: 1.0}}}}' --feedback
```

Check active lifecycle states, a single final command publisher, map-aligned scan returns, stable transforms, a plan in RViz and the action result. The configured simulation rates are 5 Hz LiDAR, 200 Hz IMU and 30 Hz wheel and filtered odometry. Compare measured wall rates with simulated time advancement. Stop the launch before changing modes.

### Map from scans

In terminal one run

```bash
ros2 launch predictive_nav_bench baseline.launch.py slam:=true benchmark:=false \
  headless:=false rviz:=true output:=runs/mapping
```

Use successive RViz Nav2 goals in observed free space to traverse the corridors and return to the start. Check that the emerging map is consistent across revisits. In terminal two run

```bash
ros2 topic echo /map --once --field info --qos-durability transient_local
timeout 5s ros2 run tf2_ros tf2_echo map odom
ros2 run nav2_map_server map_saver_cli -f "$PWD/runs/mapping/survey" --ros-args -p use_sim_time:=true
```

The saved map uses the SLAM coordinate frame. Benchmark goals use the surveyed floor coordinates. Stop the mapping launch before starting the suite.

### Headless trials and repeatability

```bash
ros2 run predictive_nav_bench run_suite.sh runs/check-a 42
ros2 run predictive_nav_bench run_suite.sh runs/check-b 42
diff runs/check-{a,b}/crossing-42/trial.json
diff runs/check-{a,b}/crossing-42/world.sdf
ros2 run predictive_nav_bench report.py runs/check-a
```

Compare spawn poses, initial scan surface error, initial gyro and final localization error in the result diagnostics. Inspect mover displacements and traces for the intended encounters. Check that controller timing samples and plans are present. Compare simulated elapsed time to wall time, examine `calls_over_50ms` and inspect Nav2 logs for missed deadlines under load. A completed suite may contain navigation failures. Retain them. If EGL fails, try the same single case with `headless:=false` on a desktop and save it under a distinct output directory.
