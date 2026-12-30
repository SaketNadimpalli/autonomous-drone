"""Start the floor keeper and the stairs marker. Each world has its own file with stairs."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = PathJoinSubstitution([FindPackageShare('drone_bringup'), 'config', 'floors.yaml'])
    use_sim_time = {'use_sim_time': LaunchConfiguration('use_sim_time')}
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true', choices=['true', 'false'],
                              description='Use the simulator clock. Set false on a real drone'),
        DeclareLaunchArgument('max_floors', default_value='2',
                              description='Most floors it can map. Each has its own slam_toolbox'),
        DeclareLaunchArgument('world', default_value='house',
                              description='Which house this is. Its stairs are in '
                                          '~/.ros/stairs_<world>.yaml'),
        Node(
            package='drone_floors',
            executable='floor_keeper',
            name='floor_keeper',
            parameters=[use_sim_time, {'floors': ParameterValue(
                LaunchConfiguration('max_floors'), value_type=int)}],
            output='screen',
        ),
        Node(
            package='drone_floors',
            executable='stairs_marker',
            name='stairs_marker',
            parameters=[config, use_sim_time, {
                'file': ['~/.ros/stairs_', LaunchConfiguration('world'), '.yaml']}],
            output='screen',
        ),
    ])
