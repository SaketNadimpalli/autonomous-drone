"""
Start SLAM: our scan filter and scan matcher, and a slam_toolbox for each floor.

slam_toolbox uses its own default settings, with config/slam.yaml on top.
"""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import yaml


def start_slam(context, *files):
    """Return a slam_toolbox for each floor. One without scans does nothing."""
    # ROS only gives settings to a node with exactly the name in the file, so read them here.
    settings = {}
    for file in files:
        text = Path(file.perform(context)).read_text()
        settings.update(yaml.safe_load(text)['slam_toolbox']['ros__parameters'])
    nodes = []
    for floor in range(1, int(LaunchConfiguration('max_floors').perform(context)) + 1):
        own = {'use_sim_time': LaunchConfiguration('use_sim_time'),
               'scan_topic': f'/floor_{floor}/scan_mapping'}
        if floor > 1:
            # Start from our corrected position, not from PX4's. Then this map lines up with the
            # one below.
            own['odom_frame'] = 'map'
        nodes.append(Node(
            package='slam_toolbox', executable='async_slam_toolbox_node',
            namespace=f'floor_{floor}', name='slam_toolbox', output='screen',
            parameters=[settings, own],
            remappings=[('/map', 'map'), ('/map_metadata', 'map_metadata')]))
    return nodes


def generate_launch_description():
    defaults = PathJoinSubstitution(
        [FindPackageShare('slam_toolbox'), 'config', 'mapper_params_online_async.yaml'])
    config = PathJoinSubstitution([FindPackageShare('drone_bringup'), 'config', 'slam.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true', choices=['true', 'false'],
                              description='Use the simulator clock. Set false on a real drone'),
        DeclareLaunchArgument('max_floors', default_value='2',
                              description='Most floors it can map. Each has its own slam_toolbox'),
        Node(
            package='drone_slam',
            executable='scan_filter',
            name='scan_filter',
            parameters=[config, {'use_sim_time': LaunchConfiguration('use_sim_time')}],
            output='screen',
        ),
        Node(
            package='drone_slam',
            executable='scan_matcher',
            name='scan_matcher',
            parameters=[config, {'use_sim_time': LaunchConfiguration('use_sim_time')}],
            output='screen',
        ),
        OpaqueFunction(function=start_slam, args=[defaults, config]),
    ])
