"""
Start the whole drone. Each module can be switched off.

ros2 launch drone_bringup drone.launch.py
ros2 launch drone_bringup drone.launch.py headless:=true rviz:=false
ros2 launch drone_bringup drone.launch.py slam:=false
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

# To add a module: write <name>.launch.py in this folder, then add a line here.
MODULES = {
    'sim': 'Gazebo, PX4 and the XRCE-DDS agent',
    'control': 'the PX4 adapter',
    'slam': 'slam_toolbox, which builds the map of each floor, and the scan matcher',
    'floors': 'the floor keeper and the stairs marker',
    'height': 'the height tracker, which uses the rangefinder',
    'voxels': 'the voxel mapper, which builds the 3D map',
    'glass': 'the glass marker, for glass you mark in RViz',
    'planning': 'the safety map, route planner and route follower',
    'exploration': 'the explorer, which waits for /explore',
    'ui': 'the goal you can drag in RViz',
    'frames': 'the fixed transforms',
    'rviz': 'RViz',
}


def generate_launch_description():
    actions = []
    for name, description in MODULES.items():
        path = PathJoinSubstitution(
            [FindPackageShare('drone_bringup'), 'launch', f'{name}.launch.py'])
        actions += [
            DeclareLaunchArgument(name, default_value='true', choices=['true', 'false'],
                                  description=f'Start {description}'),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(path),
                                     condition=IfCondition(LaunchConfiguration(name))),
        ]
    return LaunchDescription(actions)
