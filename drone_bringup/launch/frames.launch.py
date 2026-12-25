"""
Publish the fixed transforms. The adapter publishes the moving one, odom -> base_link.

map -> odom -> base_link -> link (the lidar)
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def static_transform(parent, child, x=0.0, y=0.0, z=0.0):
    return Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name=f'{parent}_to_{child}',
        arguments=['--x', str(x), '--y', str(y), '--z', str(z),
                   '--frame-id', parent, '--child-frame-id', child],
        # Its start-up line is noise. Problems still show.
        ros_arguments=['--log-level', 'warn'],
        output='screen',
    )


def generate_launch_description():
    return LaunchDescription([
        # The two match for now. Localisation will later correct drift here.
        static_transform('map', 'odom'),
        # Where the lidar beam starts, measured in Gazebo. "link" is the frame name on its scans.
        static_transform('base_link', 'link', x=0.12, z=0.075),
    ])
