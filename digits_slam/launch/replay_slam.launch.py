import os

import launch
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PACKAGE = 'digits_slam'
CONFIGS = {'default': 'slam_default.yaml', 'tuned': 'slam_tuned.yaml'}


def launch_setup(context):
    package_dir = get_package_share_directory(PACKAGE)
    slam_toolbox_dir = get_package_share_directory('slam_toolbox')

    def arg(name):
        return LaunchConfiguration(name).perform(context)

    config = arg('slam_config')
    params = (os.path.join(package_dir, 'config', CONFIGS[config])
              if config in CONFIGS else os.path.abspath(config))
    out_bag = arg('out_bag')
    if os.path.exists(out_bag):
        import shutil
        shutil.rmtree(out_bag)

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            slam_toolbox_dir, 'launch', 'online_async_launch.py')),
        launch_arguments={'use_sim_time': 'true',
                          'slam_params_file': params,
                          'autostart': 'true'}.items(),
    )
    reverser = Node(
        package=PACKAGE, executable='scan_reverser', name='scan_reverser',
        output='screen', parameters=[{'use_sim_time': True}],
        remappings=[('scan_in', '/scan'), ('scan_out', '/scan_ccw')],
    )
    record = ExecuteProcess(
        cmd=['ros2', 'bag', 'record', '--use-sim-time', '-s', 'mcap',
             '-o', out_bag, '--topics', '/tf', '/tf_static', '/odom', '/map'],
        output='screen',
    )
    play = ExecuteProcess(
        cmd=['ros2', 'bag', 'play', arg('raw_bag'), '--clock', '100',
             '--rate', arg('rate'), '--topics', '/tf', '/tf_static', '/odom',
             '/scan'],
        output='screen',
    )
    print(f'[{PACKAGE}] replay {arg("raw_bag")} params={params} -> {out_bag}')
    return [
        slam, reverser, record,
        TimerAction(period=4.0, actions=[play]),
        RegisterEventHandler(OnProcessExit(
            target_action=play,
            on_exit=[TimerAction(period=3.0, actions=[
                EmitEvent(event=launch.events.Shutdown(
                    reason='replay finished'))])])),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('raw_bag', description='Raw bag with /scan'),
        DeclareLaunchArgument('out_bag', description='Output bag path'),
        DeclareLaunchArgument('slam_config', default_value='default',
                              description='default, tuned or yaml path'),
        DeclareLaunchArgument('rate', default_value='1.0',
                              description='Playback rate'),
        OpaqueFunction(function=launch_setup),
    ])
