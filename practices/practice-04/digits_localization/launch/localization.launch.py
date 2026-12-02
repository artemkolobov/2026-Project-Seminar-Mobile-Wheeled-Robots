import math
import os

import launch
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    OpaqueFunction,
    RegisterEventHandler,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from webots_ros2_driver.wait_for_controller_connection import (
    WaitForControllerConnection,
)
from webots_ros2_driver.webots_controller import WebotsController
from webots_ros2_driver.webots_launcher import WebotsLauncher

PACKAGE = 'digits_localization'

START_X, START_Y, START_YAW = 2.0, 0.0, math.pi / 2

PARTICLES = {
    'small': {'min_particles': 200, 'max_particles': 1000},
    'large': {'min_particles': 2000, 'max_particles': 15000},
}

INIT_ERRORS = {
    'small': (0.15, -0.10, 0.25),
    'large': (0.50, -0.45, 1.00),
}

LINEAR_SPEED = 0.2
ANGULAR_SPEED = 0.09


def launch_setup(context):
    package_dir = get_package_share_directory(PACKAGE)
    turtlebot_dir = get_package_share_directory('webots_ros2_turtlebot')

    def arg(name):
        return LaunchConfiguration(name).perform(context)

    mode = arg('localization_mode')
    particles = PARTICLES[arg('particles')]
    use_sim_time = True

    if mode == 'initial':
        level = arg('init_error')
        dx, dy, dyaw = INIT_ERRORS[level]
        for name, idx in (('error_x', 0), ('error_y', 1), ('error_yaw', 2)):
            if arg(name):
                value = float(arg(name))
                dx, dy, dyaw = [value if i == idx else v
                                for i, v in enumerate((dx, dy, dyaw))]
        init_label = f'{level} error'
        description = (f'initial guess, error dx={dx} m dy={dy} m '
                       f'dyaw={dyaw} rad, particles '
                       f'{particles["min_particles"]}..'
                       f'{particles["max_particles"]}')
    else:
        dx = dy = dyaw = 0.0
        init_label = 'global'
        description = (f'global localization, particles '
                       f'{particles["min_particles"]}..'
                       f'{particles["max_particles"]}')

    experiment_name = arg('experiment_name') or (
        f'{mode}_' + (f'{arg("init_error")}err_' if mode == 'initial' else '')
        + f'{arg("particles")}particles')

    map_yaml = os.path.join(package_dir, 'maps', 'digits_06.yaml')

    webots = WebotsLauncher(
        world=os.path.join(package_dir, 'worlds', 'digits_06.wbt'),
        mode=arg('mode'),
        ros2_supervisor=False,
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', os.path.join(package_dir, 'rviz', 'config.rviz')],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(arg('use_rviz')),
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[
            {'robot_description': '<robot name=""><link name=""/></robot>'}
        ],
    )

    footprint_publisher = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        output='screen',
        arguments=['0', '0', '0', '0', '0', '0', 'base_link', 'base_footprint'],
    )

    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time, 'yaml_filename': map_yaml}],
    )

    amcl = LifecycleNode(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        namespace='',
        output='screen',
        parameters=[
            os.path.join(package_dir, 'config', 'amcl.yaml'),
            {
                'use_sim_time': use_sim_time,
                **particles,
                'set_initial_pose': mode == 'initial',
                'initial_pose.x': START_X + dx,
                'initial_pose.y': START_Y + dy,
                'initial_pose.yaw': START_YAW + dyaw,
            },
        ],
    )

    lifecycle = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'autostart': True,
            'node_names': ['map_server', 'amcl'],
        }],
    )

    global_initializer = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=amcl,
            goal_state='active',
            entities=[TimerAction(period=2.0, actions=[ExecuteProcess(
                cmd=['ros2', 'service', 'call',
                     '/reinitialize_global_localization',
                     'std_srvs/srv/Empty', '{}'],
                output='screen',
            )])],
        ),
        condition=IfCondition(str(mode == 'global')),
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
        package='controller_manager',
        executable='spawner',
        output='screen',
        arguments=[
            'diffdrive_controller',
            '--controller-ros-args=-p '
            'diffdrive_controller:wheel_separation_multiplier:=1.1',
        ] + controller_manager_timeout,
    )
    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        output='screen',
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

    velocity_publisher = ExecuteProcess(
        cmd=[
            'ros2', 'topic', 'pub', '--use-sim-time', '--rate', '10',
            '/cmd_vel', 'geometry_msgs/msg/TwistStamped',
            '{header: {stamp: now, frame_id: base_link}, twist: {linear: {x: '
            + str(LINEAR_SPEED) + '}, angular: {z: ' + str(ANGULAR_SPEED)
            + '}}}',
        ],
        output='screen',
    )

    waiting_nodes = WaitForControllerConnection(
        target_driver=turtlebot_driver,
        nodes_to_start=[diffdrive_controller_spawner,
                        joint_state_broadcaster_spawner],
    )

    collector = Node(
        package=PACKAGE,
        executable='collector',
        name='localization_collector',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'duration': float(arg('duration')),
            'position_threshold': float(arg('position_threshold')),
            'yaw_threshold': float(arg('yaw_threshold')),
            'confirm_time': float(arg('confirm_time')),
            'output_dir': arg('results_dir'),
            'experiment_name': experiment_name,
            'description': description,
            'map_yaml': map_yaml,
            **particles,
        }],
    )

    actions = [
        webots, rviz, robot_state_publisher, footprint_publisher, map_server,
        global_initializer, amcl, lifecycle, supervisor_driver,
        turtlebot_driver, velocity_publisher, waiting_nodes, collector,
        RegisterEventHandler(OnProcessExit(
            target_action=webots,
            on_exit=[EmitEvent(event=launch.events.Shutdown())])),
    ]
    if arg('shutdown_on_finish').lower() == 'true':
        actions.append(RegisterEventHandler(OnProcessExit(
            target_action=collector,
            on_exit=[EmitEvent(event=launch.events.Shutdown(
                reason='data collection finished'))])))
    print(f'[{PACKAGE}] experiment {experiment_name}: {description} '
          f'({init_label})')
    return actions


def generate_launch_description():
    default_results = os.path.expanduser('~/practices_ws/src/practice-04/results')
    return LaunchDescription([
        DeclareLaunchArgument(
            'localization_mode', default_value='initial',
            choices=['initial', 'global'], description='AMCL initialization'),
        DeclareLaunchArgument(
            'particles', default_value='small', choices=['small', 'large'],
            description='small: 200..1000 particles, large: 2000..15000'),
        DeclareLaunchArgument(
            'init_error', default_value='small', choices=['small', 'large'],
            description='Initial guess error preset (initial mode only)'),
        DeclareLaunchArgument('error_x', default_value='',
                              description='Override x error of the guess, m'),
        DeclareLaunchArgument('error_y', default_value='',
                              description='Override y error of the guess, m'),
        DeclareLaunchArgument('error_yaw', default_value='',
                              description='Override yaw error, rad'),
        DeclareLaunchArgument('duration', default_value='150.0',
                              description='Experiment duration, sim seconds'),
        DeclareLaunchArgument('position_threshold', default_value='0.15',
                              description='Position error threshold, m'),
        DeclareLaunchArgument('yaw_threshold', default_value='0.1',
                              description='Yaw error threshold, rad'),
        DeclareLaunchArgument('confirm_time', default_value='20.0',
                              description='Convergence confirmation time, s'),
        DeclareLaunchArgument('results_dir', default_value=default_results,
                              description='Directory for plots and data'),
        DeclareLaunchArgument('experiment_name', default_value='',
                              description='Output file name (auto if empty)'),
        DeclareLaunchArgument('mode', default_value='realtime',
                              description='Webots startup mode'),
        DeclareLaunchArgument('use_rviz', default_value='true',
                              description='Start RViz'),
        DeclareLaunchArgument('shutdown_on_finish', default_value='true',
                              description='Stop everything after collection'),
        OpaqueFunction(function=launch_setup),
    ])
