from pathlib import Path
from runpy import run_path
from time import time_ns

from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import (
    ExecuteProcess,
    SetEnvironmentVariable,
)
from launch_ros.actions import Node


def generate_launch_description():
    run = f'forecast-{time_ns()}'
    # Use the same Nav2 configuration as the predictive Gazebo trials.
    root = Path(__file__).resolve().parents[1]
    fixture = run_path(str(root / 'tools/mppi/run.py'))['fixture']
    bench = fixture('gaussian')
    bench.ARGS.update(scenario='crossing', output=str(root / 'runs' / run))
    view = Path(share('predictive_nav_prediction')) / 'rviz/prediction.rviz'
    sim = [{'use_sim_time': True}]

    return LaunchDescription([
        SetEnvironmentVariable('ROS_DOMAIN_ID', '87'),
        SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST'),
        SetEnvironmentVariable('GZ_PARTITION', run),

        Node(
            package='predictive_nav_tracking',
            executable='tracker',
            parameters=sim,
            output='screen',
        ),

        Node(
            package='predictive_nav_prediction',
            executable='predictor',
            parameters=sim,
            output='screen',
        ),

        ExecuteProcess(
            cmd=['bash', '-c', """
                echo 'Waiting for LiDAR and odom transforms...'
                timeout 45s ros2 topic echo /tracked_obstacles \
                  predictive_nav_msgs/msg/TrackedObstacleArray --once \
                  >/dev/null || {
                    echo 'Tracker unavailable. Check Gazebo, clock and TF.'
                    exit 1
                }
                echo 'Tracking ready. Opening RViz.'
                exec rviz2 -d "$1" --ros-args -p use_sim_time:=true
            """, 'forecast-view', str(view)],
            output='screen',
        ),

        bench.generate_launch_description(),
    ])
