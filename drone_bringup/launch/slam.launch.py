"""
Start SLAM: our scan filter, slam_toolbox, and our scan matcher.

slam_toolbox uses its own default settings, with config/slam.yaml on top.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    defaults = PathJoinSubstitution(
        [FindPackageShare('slam_toolbox'), 'config', 'mapper_params_online_async.yaml'])
    config = PathJoinSubstitution([FindPackageShare('drone_bringup'), 'config', 'slam.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true', choices=['true', 'false'],
                              description='Use the simulator clock. Set false on a real drone'),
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
        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            parameters=[defaults, config,
                        {'use_sim_time': LaunchConfiguration('use_sim_time')}],
            output='screen',
        ),
    ])
