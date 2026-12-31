"""Run tracking and prediction against an existing LaserScan and TF tree."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    clock = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    frame = ParameterValue(LaunchConfiguration('tracking_frame'), value_type=str)
    return LaunchDescription([
        DeclareLaunchArgument('scan', default_value='/scan', description='LaserScan topic'),
        DeclareLaunchArgument('tracking_frame', default_value='odom',
                              description='Continuous fixed frame for tracks and forecasts'),
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='Use /clock for both nodes'),
        Node(package='predictive_nav_tracking', executable='tracker',
             remappings=[('scan', LaunchConfiguration('scan'))],
             parameters=[{'use_sim_time': clock, 'tracking_frame': frame}], output='screen'),
        Node(package='predictive_nav_prediction', executable='predictor',
             parameters=[{'use_sim_time': clock}], output='screen'),
    ])
