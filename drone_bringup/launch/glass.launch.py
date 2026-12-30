"""Start the glass marker, for glass you mark by hand in RViz. Each world has its own file."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true', choices=['true', 'false'],
                              description='Use the simulator clock. Set false on a real drone'),
        DeclareLaunchArgument('world', default_value='house',
                              description='Which house this is. Its glass is in '
                                          '~/.ros/glass_<world>.yaml'),
        Node(
            package='drone_glass',
            executable='glass_marker',
            name='glass_marker',
            parameters=[{
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'file': ['~/.ros/glass_', LaunchConfiguration('world'), '.yaml'],
            }],
            output='screen',
        ),
    ])
