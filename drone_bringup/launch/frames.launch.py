"""
Publish the fixed transforms.

The moving ones come from the adapter (odom -> base_link and base_footprint) and from SLAM
(map -> odom).

map -> odom -> base_link -> lidar_link, flow_link, lidar_sensor_link (the rangefinder)
                         -> camera_link -> camera_optical_link

Sensor positions come from the drone's model file, so they are written in one place only:
a frame called <name>_mount there becomes base_link -> <name>_link here.
"""
import math
import os
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def static_transform(parent, child, x='0', y='0', z='0', roll='0', pitch='0', yaw='0',
                     condition=None):
    return Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name=f'{parent}_to_{child}',
        arguments=['--x', x, '--y', y, '--z', z,
                   '--roll', roll, '--pitch', pitch, '--yaw', yaw,
                   '--frame-id', parent, '--child-frame-id', child],
        # Its start-up line is noise. Problems still show.
        ros_arguments=['--log-level', 'warn'],
        output='screen',
        condition=condition,
    )


def sensor_transforms(context):
    path = os.path.join(get_package_share_directory('drone_description'), 'models',
                        LaunchConfiguration('model').perform(context), 'model.sdf')
    if not os.path.isfile(path):
        return []       # one of PX4's own models: no sensors of ours on it
    return [static_transform('base_link', frame.get('name').replace('_mount', '_link'),
                             *frame.findtext('pose').split())
            for frame in ET.parse(path).getroot().find('model').findall('frame')
            if frame.get('name').endswith('_mount')]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('model', default_value='x500_explorer',
                              description='Drone model to read the sensor positions from'),
        DeclareLaunchArgument('slam', default_value='true', choices=['true', 'false'],
                              description='Set false to fix map to odom, when SLAM is off'),
        static_transform('map', 'odom', condition=UnlessCondition(LaunchConfiguration('slam'))),
        # ROS images use their own axes: x right, y down, z forward.
        static_transform('camera_link', 'camera_optical_link',
                         roll=str(-math.pi / 2), yaw=str(-math.pi / 2)),
        OpaqueFunction(function=sensor_transforms),
    ])
