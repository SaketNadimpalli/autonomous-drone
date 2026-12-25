"""
Start the simulator: Gazebo, PX4 and the XRCE-DDS agent.

Build PX4 once first, with "make px4_sitl" in the PX4 folder.
"""
import os

from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, ExecuteProcess,
                            RegisterEventHandler, Shutdown)
from launch.conditions import UnlessCondition
from launch.event_handlers import OnProcessIO
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution


def generate_launch_description():
    px4_dir = LaunchConfiguration('px4_dir')
    world = LaunchConfiguration('world')
    build = PathJoinSubstitution([px4_dir, 'build', 'px4_sitl_default'])
    models = PathJoinSubstitution([px4_dir, 'Tools', 'simulation', 'gz', 'models'])
    worlds = PathJoinSubstitution([px4_dir, 'Tools', 'simulation', 'gz', 'worlds'])
    plugins = PathJoinSubstitution([build, 'src', 'modules', 'simulation', 'gz_plugins'])
    server_config = PathJoinSubstitution(
        [px4_dir, 'src', 'modules', 'simulation', 'gz_bridge', 'server.config'])

    px4 = ExecuteProcess(
        name='px4',
        cmd=[PathJoinSubstitution([build, 'bin', 'px4']), '-d'],
        additional_env={
            'PX4_GZ_STANDALONE': '1',       # this file starts Gazebo, not PX4
            'PX4_GZ_WORLD': world,
            'PX4_GZ_MODELS': models,
            'PX4_SIM_MODEL': ['gz_', LaunchConfiguration('model')],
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

    def when_px4_started(event):
        if b'Startup script returned successfully' in event.text:
            return allow_arming

    return LaunchDescription([
        DeclareLaunchArgument('model', default_value='x500',
                              description='Drone model, for example x500 or x500_lidar_2d'),
        DeclareLaunchArgument('world', default_value='default',
                              description='Gazebo world, for example default or walls'),
        DeclareLaunchArgument('headless', default_value='false', choices=['true', 'false'],
                              description='Run without the Gazebo window'),
        DeclareLaunchArgument('px4_dir', default_value=os.path.expanduser('~/PX4-Autopilot'),
                              description='PX4 source folder'),

        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', models),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', worlds),
        AppendEnvironmentVariable('GZ_SIM_SYSTEM_PLUGIN_PATH', plugins),

        ExecuteProcess(
            name='gazebo',
            cmd=['gz', 'sim', '-r', '-s', '--verbose=1',
                 PathJoinSubstitution([worlds, [world, '.sdf']])],
            additional_env={'GZ_SIM_SERVER_CONFIG_PATH': server_config},
            output='screen',
            on_exit=Shutdown(reason='Gazebo stopped'),
        ),
        # Closing the window leaves the simulation running.
        ExecuteProcess(
            name='gazebo_gui',
            cmd=['gz', 'sim', '-g'],
            output='log',
            condition=UnlessCondition(LaunchConfiguration('headless')),
        ),
        px4,
        RegisterEventHandler(OnProcessIO(target_action=px4, on_stdout=when_px4_started)),
        ExecuteProcess(
            name='agent',
            cmd=['MicroXRCEAgent', 'udp4', '-p', '8888'],
            output='log',       # very chatty: read it in ~/.ros/log if needed
            on_exit=Shutdown(reason='XRCE-DDS agent stopped'),
        ),
    ])
