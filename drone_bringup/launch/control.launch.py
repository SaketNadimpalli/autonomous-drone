"""Start the PX4 adapter, using the settings in config/px4_adapter.yaml."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = PathJoinSubstitution(
        [FindPackageShare('drone_bringup'), 'config', 'px4_adapter.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('log_level', default_value='info',
                              choices=['debug', 'info', 'warn', 'error'],
                              description='How much our own nodes print'),
        DeclareLaunchArgument('use_sim_time', default_value='true', choices=['true', 'false'],
                              description='Use the simulator clock. Set false on a real drone'),
        Node(
            package='px4_adapter',
            executable='adapter',
            name='px4_adapter',
            parameters=[config, {'use_sim_time': LaunchConfiguration('use_sim_time')}],
            # Only our node, so debug mode is not flooded by ROS internals.
            arguments=['--ros-args', '--log-level',
                       ['px4_adapter:=', LaunchConfiguration('log_level')]],
            output='screen',
        ),
    ])
