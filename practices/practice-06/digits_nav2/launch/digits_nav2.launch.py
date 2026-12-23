import os

from ament_index_python.packages import get_package_share_directory
import launch
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent,
                            IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from webots_ros2_driver.wait_for_controller_connection import (
    WaitForControllerConnection)
from webots_ros2_driver.webots_controller import WebotsController
from webots_ros2_driver.webots_launcher import WebotsLauncher

PACKAGE = 'digits_nav2'
PARAMS = {
    'tuned': 'nav2_params.yaml',
    'initial': 'nav2_params_initial.yaml',
}


def resolve_params(package_dir, value):
    if value in PARAMS:
        return os.path.join(package_dir, 'config', PARAMS[value])
    return os.path.abspath(os.path.expanduser(value))


def launch_setup(context):
    package_dir = get_package_share_directory(PACKAGE)
    turtlebot_dir = get_package_share_directory('webots_ros2_turtlebot')

    def arg(name):
        return LaunchConfiguration(name).perform(context)

    use_sim_time = True
    params_file = resolve_params(package_dir, arg('params'))
    map_file = arg('map') or os.path.join(package_dir, 'maps',
                                          'digits_06.yaml')
    world = os.path.join(package_dir, 'worlds', 'digits_06.wbt')
    print(f'[{PACKAGE}] world={world} map={map_file} params={params_file}')

    webots = WebotsLauncher(world=world, mode=arg('mode'),
                            ros2_supervisor=False)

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
    supervisor_driver = WebotsController(
        robot_name='ground_truth_supervisor',
        parameters=[{
            'robot_description': os.path.join(
                package_dir, 'urdf', 'ground_truth_supervisor.urdf'),
            'use_sim_time': use_sim_time,
        }],
        respawn=True,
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
    controller_manager_timeout = ['--controller-manager-timeout', '50']
    spawners = [
        Node(
            package='controller_manager', executable='spawner',
            output='screen',
            arguments=[
                'diffdrive_controller',
                '--controller-ros-args=-p '
                'diffdrive_controller:wheel_separation_multiplier:=1.1',
            ] + controller_manager_timeout,
        ),
        Node(
            package='controller_manager', executable='spawner',
            output='screen',
            arguments=['joint_state_broadcaster'] + controller_manager_timeout,
        ),
    ]
    waiting_nodes = WaitForControllerConnection(
        target_driver=turtlebot_driver, nodes_to_start=spawners)

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(package_dir, 'launch', 'nav2.launch.py')),
        launch_arguments={
            'map': map_file,
            'params_file': params_file,
            'use_sim_time': str(use_sim_time).lower(),
            'autostart': 'true',
            'log_level': arg('log_level'),
        }.items(),
    )
    rviz = Node(
        package='rviz2', executable='rviz2', name='rviz2', output='screen',
        arguments=['-d', os.path.join(package_dir, 'rviz', 'nav2.rviz')],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(arg('use_rviz')),
    )
    return [
        webots, robot_state_publisher, footprint_publisher, supervisor_driver,
        turtlebot_driver, waiting_nodes, navigation, rviz,
        RegisterEventHandler(OnProcessExit(
            target_action=webots,
            on_exit=[EmitEvent(event=launch.events.Shutdown())])),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'params', default_value='tuned',
            description='Nav2 parameters: tuned, initial or a path to YAML'),
        DeclareLaunchArgument(
            'map', default_value='',
            description='map_server YAML (default: maps/digits_06.yaml)'),
        DeclareLaunchArgument('mode', default_value='realtime',
                              description='Webots startup mode'),
        DeclareLaunchArgument('use_rviz', default_value='true',
                              description='Start RViz'),
        DeclareLaunchArgument('log_level', default_value='info',
                              description='Nav2 log level'),
        OpaqueFunction(function=launch_setup),
    ])
