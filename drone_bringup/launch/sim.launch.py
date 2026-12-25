"""
Start the simulator: Gazebo, PX4, the XRCE-DDS agent and the Gazebo -> ROS bridge.

Build PX4 once first, with "make px4_sitl" in the PX4 folder.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, ExecuteProcess,
                            OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable,
                            Shutdown)
from launch.conditions import UnlessCondition
from launch.event_handlers import OnProcessIO
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


DESCRIPTION = get_package_share_directory('drone_description')
OUR_MODELS = os.path.join(DESCRIPTION, 'models')
OUR_WORLDS = os.path.join(DESCRIPTION, 'worlds')


def find_model(context):
    """Tell PX4 where the drone model is: in drone_description, or one of PX4's own."""
    model = LaunchConfiguration('model').perform(context)
    px4_models = os.path.join(LaunchConfiguration('px4_dir').perform(context),
                              'Tools', 'simulation', 'gz', 'models')
    if os.path.isdir(os.path.join(OUR_MODELS, model)):
        return [
            SetEnvironmentVariable('PX4_GZ_MODELS', OUR_MODELS),
            # Our models all fly with PX4's stock x500 settings (airframe 4001).
            SetEnvironmentVariable('PX4_SYS_AUTOSTART', '4001'),
        ]
    if os.path.isdir(os.path.join(px4_models, model)):
        return [SetEnvironmentVariable('PX4_GZ_MODELS', px4_models)]
    raise RuntimeError(f'No drone model "{model}" in {OUR_MODELS} or {px4_models}')


def start_gazebo(context):
    """Start the Gazebo server with a world from drone_description, or one of PX4's own."""
    world = LaunchConfiguration('world').perform(context) + '.sdf'
    px4_dir = LaunchConfiguration('px4_dir').perform(context)
    px4_worlds = os.path.join(px4_dir, 'Tools', 'simulation', 'gz', 'worlds')
    for folder in (OUR_WORLDS, px4_worlds):
        if os.path.isfile(os.path.join(folder, world)):
            break
    else:
        raise RuntimeError(f'No world "{world}" in {OUR_WORLDS} or {px4_worlds}')
    return [ExecuteProcess(
        name='gazebo',
        cmd=['gz', 'sim', '-r', '-s', '--verbose=1', os.path.join(folder, world)],
        additional_env={'GZ_SIM_SERVER_CONFIG_PATH': os.path.join(
            px4_dir, 'src', 'modules', 'simulation', 'gz_bridge', 'server.config')},
        output='screen',
        on_exit=Shutdown(reason='Gazebo stopped'),
    )]


def generate_launch_description():
    px4_dir = LaunchConfiguration('px4_dir')
    world = LaunchConfiguration('world')
    build = PathJoinSubstitution([px4_dir, 'build', 'px4_sitl_default'])
    models = PathJoinSubstitution([px4_dir, 'Tools', 'simulation', 'gz', 'models'])
    worlds = PathJoinSubstitution([px4_dir, 'Tools', 'simulation', 'gz', 'worlds'])
    plugins = PathJoinSubstitution([build, 'src', 'modules', 'simulation', 'gz_plugins'])

    px4 = ExecuteProcess(
        name='px4',
        cmd=[PathJoinSubstitution([build, 'bin', 'px4']), '-d'],
        additional_env={
            'PX4_GZ_STANDALONE': '1',       # this file starts Gazebo, not PX4
            'PX4_GZ_WORLD': world,
            'PX4_SIM_MODEL': ['gz_', LaunchConfiguration('model')],
            # SIMULATION ONLY: PX4 runs on the Gazebo clock, like every ROS node here,
            # so it must not shift its timestamps to this computer's clock.
            'PX4_PARAM_UXRCE_DDS_SYNCT': '0',
            # Real drone too: use the rangefinder as the height reference only when almost
            # still and within 1 m of the floor. Otherwise flying off the edge of a table
            # looks like a sudden climb, and PX4 dives into the floor.
            'PX4_PARAM_EKF2_RNG_A_VMAX': '0.1',
            'PX4_PARAM_EKF2_RNG_A_HMAX': '1.0',
        },
        output='screen',
        on_exit=Shutdown(reason='PX4 stopped'),
    )

    # SIMULATION ONLY: arm without a ground station. Never use on a real drone.
    # Set after startup, because PX4's own startup files change it to 2, and PX4
    # forgets saved settings whenever the drone model changes.
    allow_arming = ExecuteProcess(
        name='sim_settings',
        cmd=[PathJoinSubstitution([build, 'bin', 'px4-param']), 'set', 'NAV_DLL_ACT', '0'],
        output='screen',
    )

    # PX4 needs this sensor on its default Gazebo topic, so it cannot have a short name.
    gz_range = ['/world/', world, '/model/', LaunchConfiguration('model'),
                '_0/link/lidar_sensor_link/sensor/lidar/scan']
    # On a real drone, each sensor's own driver publishes these instead of the bridge.
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='gz_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                   '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                   '/camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
                   '/camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
                   '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
                   '/camera_points/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
                   [*gz_range, '@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan']],
        remappings=[('/camera_points/points', '/camera/points'), (gz_range, '/range')],
        output='screen',
        on_exit=Shutdown(reason='Gazebo bridge stopped'),
    )

    def when_px4_started(event):
        if b'Startup script returned successfully' in event.text:
            return allow_arming

    return LaunchDescription([
        DeclareLaunchArgument('model', default_value='x500_explorer',
                              description='Drone model, from drone_description or PX4'),
        DeclareLaunchArgument('world', default_value='house',
                              description='Gazebo world, from drone_description or PX4'),
        DeclareLaunchArgument('headless', default_value='false', choices=['true', 'false'],
                              description='Run without the Gazebo window'),
        DeclareLaunchArgument('px4_dir', default_value=os.path.expanduser('~/PX4-Autopilot'),
                              description='PX4 source folder'),

        OpaqueFunction(function=find_model),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', OUR_MODELS),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', models),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', worlds),
        AppendEnvironmentVariable('GZ_SIM_SYSTEM_PLUGIN_PATH', plugins),

        OpaqueFunction(function=start_gazebo),
        # Closing the window leaves the simulation running.
        ExecuteProcess(
            name='gazebo_gui',
            cmd=['gz', 'sim', '-g'],
            output='log',
            condition=UnlessCondition(LaunchConfiguration('headless')),
        ),
        bridge,
        px4,
        RegisterEventHandler(OnProcessIO(target_action=px4, on_stdout=when_px4_started)),
        ExecuteProcess(
            name='agent',
            cmd=['MicroXRCEAgent', 'udp4', '-p', '8888'],
            output='log',       # very chatty: read it in ~/.ros/log if needed
            on_exit=Shutdown(reason='XRCE-DDS agent stopped'),
        ),
    ])
