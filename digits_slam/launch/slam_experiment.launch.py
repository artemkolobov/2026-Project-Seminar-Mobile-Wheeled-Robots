import math
import os
import re
import shutil
import tempfile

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
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from webots_ros2_driver.wait_for_controller_connection import (
    WaitForControllerConnection,
)
from webots_ros2_driver.webots_controller import WebotsController
from webots_ros2_driver.webots_launcher import WebotsLauncher

PACKAGE = 'digits_slam'

START_X, START_Y, START_YAW = 2.0, 0.0, math.pi / 2

SLAM_CONFIGS = {
    'default': 'slam_default.yaml',
    'tuned': 'slam_tuned.yaml',
}

BAG_TOPICS = ['/tf', '/tf_static', '/odom', '/map']


def default_bag_dir():
    share = get_package_share_directory(PACKAGE)
    package_xml = os.path.realpath(os.path.join(share, 'package.xml'))
    source_dir = os.path.dirname(package_xml)
    if os.path.basename(os.path.dirname(source_dir)) == 'share':
        return os.path.expanduser(
            '~/practices_ws/src/practice-05/digits_slam/bags')
    return os.path.join(source_dir, 'bags')


def make_world(package_dir, encoder_noise):
    work_dir = tempfile.mkdtemp(prefix='digits_slam_')
    os.makedirs(os.path.join(work_dir, 'worlds'))
    os.symlink(os.path.join(package_dir, 'protos'),
               os.path.join(work_dir, 'protos'))
    with open(os.path.join(package_dir, 'worlds', 'digits_06.wbt')) as f:
        world = f.read()
    world, count = re.subn(r'encoderNoise\s+[-+0-9.eE]+',
                           f'encoderNoise {encoder_noise:g}', world)
    if count != 1:
        raise RuntimeError('encoderNoise field not found in the world')
    noise_tag = f'{encoder_noise:g}'.replace('.', 'p')
    path = os.path.join(work_dir, 'worlds',
                        f'digits_06_noise_{noise_tag}.wbt')
    with open(path, 'w') as f:
        f.write(world)
    return path


def launch_setup(context):
    package_dir = get_package_share_directory(PACKAGE)
    turtlebot_dir = get_package_share_directory('webots_ros2_turtlebot')
    slam_toolbox_dir = get_package_share_directory('slam_toolbox')

    def arg(name):
        return LaunchConfiguration(name).perform(context)

    def flag(name):
        return arg(name).lower() in ('1', 'true', 'yes')

    use_sim_time = True
    slam_config = arg('slam_config')
    if slam_config in SLAM_CONFIGS:
        slam_params_file = os.path.join(
            package_dir, 'config', SLAM_CONFIGS[slam_config])
    else:
        slam_params_file = os.path.abspath(slam_config)
        slam_config = os.path.splitext(os.path.basename(slam_config))[0]
    encoder_noise = float(arg('encoder_noise'))
    use_slam = flag('use_slam')
    experiment = arg('experiment_name') or (
        f'{slam_config}_noise_{encoder_noise:g}')

    world_path = make_world(package_dir, encoder_noise)
    webots = WebotsLauncher(world=world_path, mode=arg('mode'),
                            ros2_supervisor=False)

    rviz = Node(
        package='rviz2', executable='rviz2', name='rviz2', output='screen',
        arguments=['-d', os.path.join(package_dir, 'rviz', 'slam.rviz')],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(arg('use_rviz')),
    )

    robot_state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': '<robot name=""><link name="base_link"/>'
                                 '</robot>',
            'use_sim_time': use_sim_time,
        }],
    )

    footprint_publisher = Node(
        package='tf2_ros', executable='static_transform_publisher',
        output='screen',
        arguments=['--frame-id', 'base_link',
                   '--child-frame-id', 'base_footprint'],
    )

    world_to_map = Node(
        package='tf2_ros', executable='static_transform_publisher',
        output='screen', name='world_to_map',
        arguments=['--x', str(START_X), '--y', str(START_Y),
                   '--yaw', repr(START_YAW),
                   '--frame-id', 'world', '--child-frame-id', 'map'],
    )

    map_server = Node(
        package='nav2_map_server', executable='map_server',
        name='map_server', output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'yaml_filename': os.path.join(
                package_dir, 'maps', 'digits_06_reference.yaml'),
            'topic_name': 'reference_map',
            'frame_id': 'world',
        }],
    )

    scan_reverser = Node(
        package=PACKAGE, executable='scan_reverser', name='scan_reverser',
        output='screen', parameters=[{'use_sim_time': use_sim_time}],
        remappings=[('scan_in', '/scan'), ('scan_out', '/scan_ccw')],
    )

    lifecycle_nodes = ['map_server']
    actions = []
    if use_slam:
        lifecycle_nodes.append('slam_toolbox')
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                slam_toolbox_dir, 'launch', 'online_async_launch.py')),
            launch_arguments={
                'use_sim_time': str(use_sim_time).lower(),
                'slam_params_file': slam_params_file,
                'use_lifecycle_manager': 'true',
            }.items(),
        ))

    lifecycle = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_slam', output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'autostart': True,
            'node_names': lifecycle_nodes,
        }],
    )

    supervisor_driver = WebotsController(
        robot_name='ground_truth_supervisor',
        parameters=[{
            'robot_description': os.path.join(
                package_dir, 'urdf', 'ground_truth_supervisor.urdf'),
            'use_sim_time': use_sim_time,
        }],
        respawn=True,
    )

    controller_manager_timeout = ['--controller-manager-timeout', '50']
    diffdrive_controller_spawner = Node(
        package='controller_manager', executable='spawner', output='screen',
        arguments=[
            'diffdrive_controller',
            '--controller-ros-args=-p '
            'diffdrive_controller:wheel_separation_multiplier:=1.1',
        ] + controller_manager_timeout,
    )
    joint_state_broadcaster_spawner = Node(
        package='controller_manager', executable='spawner', output='screen',
        arguments=['joint_state_broadcaster'] + controller_manager_timeout,
    )

    turtlebot_driver = WebotsController(
        robot_name='TurtleBot3Burger',
        parameters=[
            {
                'robot_description': os.path.join(
                    turtlebot_dir, 'resource', 'turtlebot_webots.urdf'),
                'use_sim_time': use_sim_time,
                'set_robot_state_publisher': True,
            },
            os.path.join(turtlebot_dir, 'resource', 'ros2control.yml'),
        ],
        remappings=[
            ('/diffdrive_controller/cmd_vel', '/cmd_vel'),
            ('/diffdrive_controller/odom', '/odom'),
        ],
        respawn=True,
    )

    linear = float(arg('linear_speed'))
    angular = float(arg('angular_speed'))
    velocity_publisher = ExecuteProcess(
        cmd=[
            'ros2', 'topic', 'pub', '--use-sim-time', '--rate', '10',
            '/cmd_vel', 'geometry_msgs/msg/TwistStamped',
            '{header: {stamp: now, frame_id: base_link}, twist: {linear: '
            f'{{x: {linear}}}, angular: {{z: {angular}}}}}}}',
        ],
        output='screen',
    )

    waiting_nodes = WaitForControllerConnection(
        target_driver=turtlebot_driver,
        nodes_to_start=[diffdrive_controller_spawner,
                        joint_state_broadcaster_spawner],
    )

    lap_monitor = Node(
        package=PACKAGE, executable='lap_monitor', name='lap_monitor',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'laps': int(arg('laps')),
            'tail_time': float(arg('tail_time')),
            'max_time': float(arg('max_time')),
        }],
    )

    if flag('record'):
        bag_dir = arg('bag_dir') or default_bag_dir()
        os.makedirs(bag_dir, exist_ok=True)
        bag_path = os.path.join(bag_dir, experiment)
        if os.path.exists(bag_path):
            if flag('overwrite'):
                shutil.rmtree(bag_path)
            else:
                suffix = 1
                while os.path.exists(f'{bag_path}_{suffix}'):
                    suffix += 1
                bag_path = f'{bag_path}_{suffix}'
        topics = BAG_TOPICS + [t for t in arg('extra_topics').split(',') if t]
        actions.append(ExecuteProcess(
            cmd=['ros2', 'bag', 'record', '--use-sim-time', '-s', 'mcap',
                 '-o', bag_path] + topics,
            output='screen',
        ))
        print(f'[{PACKAGE}] recording {topics} to {bag_path}')

    print(f'[{PACKAGE}] experiment {experiment}: slam={use_slam} '
          f'params={slam_params_file}, encoderNoise={encoder_noise:g}, '
          f'cmd_vel=({linear}, {angular}), world={world_path}')

    return actions + [
        webots, rviz, scan_reverser, robot_state_publisher,
        footprint_publisher,
        world_to_map, map_server, lifecycle, supervisor_driver,
        turtlebot_driver, velocity_publisher, waiting_nodes, lap_monitor,
        RegisterEventHandler(OnProcessExit(
            target_action=webots,
            on_exit=[EmitEvent(event=launch.events.Shutdown())])),
        RegisterEventHandler(OnProcessExit(
            target_action=lap_monitor,
            on_exit=[EmitEvent(event=launch.events.Shutdown(
                reason='experiment finished'))])),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'slam_config', default_value='default',
            description='slam_toolbox parameters: default, tuned or a path '
                        'to a yaml file'),
        DeclareLaunchArgument(
            'encoder_noise', default_value='0.0',
            description='encoderNoise of the wheel position sensors, rad'),
        DeclareLaunchArgument(
            'experiment_name', default_value='',
            description='Bag name (default: <slam_config>_noise_<noise>)'),
        DeclareLaunchArgument(
            'bag_dir', default_value='',
            description='Directory for bags (default: <package>/bags)'),
        DeclareLaunchArgument('record', default_value='true',
                              description='Record ros2 bag'),
        DeclareLaunchArgument('overwrite', default_value='false',
                              description='Overwrite an existing bag'),
        DeclareLaunchArgument(
            'extra_topics', default_value='',
            description='Comma separated additional topics to record'),
        DeclareLaunchArgument(
            'use_slam', default_value='true',
            description='Start slam_toolbox (false: raw data for replay)'),
        DeclareLaunchArgument('laps', default_value='4',
                              description='Number of laps around the digits'),
        DeclareLaunchArgument(
            'tail_time', default_value='8.0',
            description='Sim seconds to keep running after the last lap'),
        DeclareLaunchArgument('max_time', default_value='600.0',
                              description='Safety limit, sim seconds'),
        DeclareLaunchArgument('linear_speed', default_value='0.2',
                              description='Constant linear speed, m/s'),
        DeclareLaunchArgument('angular_speed', default_value='0.09',
                              description='Constant angular speed, rad/s'),
        DeclareLaunchArgument('mode', default_value='realtime',
                              description='Webots startup mode'),
        DeclareLaunchArgument('use_rviz', default_value='true',
                              description='Start RViz'),
        OpaqueFunction(function=launch_setup),
    ])
