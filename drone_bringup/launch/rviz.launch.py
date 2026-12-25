"""Open RViz with the drone's saved view."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    view = PathJoinSubstitution([FindPackageShare('drone_bringup'), 'rviz', 'drone.rviz'])
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true', choices=['true', 'false'],
                              description='Use the simulator clock. Set false on a real drone'),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', view],
            parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
            output='log',
        ),
    ])
