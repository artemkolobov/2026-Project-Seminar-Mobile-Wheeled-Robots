from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile

LOCALIZATION_NODES = ['map_server', 'amcl']
NAVIGATION_NODES = ['controller_server', 'planner_server',
                    'behavior_server', 'bt_navigator']


def generate_launch_description():
    map_file = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    log_level = LaunchConfiguration('log_level')

    params = ParameterFile(params_file, allow_substs=True)
    common = [params, {'use_sim_time': use_sim_time}]
    ros_args = ['--ros-args', '--log-level', log_level]

    def nav_node(package, executable, name=None, extra=None):
        return Node(
            package=package, executable=executable,
            name=name or executable, output='screen',
            parameters=common + (extra or []), arguments=ros_args)

    nodes = [
        nav_node('nav2_map_server', 'map_server',
                 extra=[{'yaml_filename': map_file}]),
        nav_node('nav2_amcl', 'amcl'),
        nav_node('nav2_controller', 'controller_server'),
        nav_node('nav2_planner', 'planner_server'),
        nav_node('nav2_behaviors', 'behavior_server'),
        nav_node('nav2_bt_navigator', 'bt_navigator'),
        Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='lifecycle_manager_localization', output='screen',
            arguments=ros_args,
            parameters=[{'use_sim_time': use_sim_time,
                         'autostart': autostart,
                         'node_names': LOCALIZATION_NODES}]),
        Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='lifecycle_manager_navigation', output='screen',
            arguments=ros_args,
            parameters=[{'use_sim_time': use_sim_time,
                         'autostart': autostart,
                         'node_names': NAVIGATION_NODES}]),
    ]

    return LaunchDescription([
        DeclareLaunchArgument('map', description='map_server YAML file'),
        DeclareLaunchArgument('params_file',
                              description='Nav2 parameters YAML file'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('log_level', default_value='info'),
    ] + nodes)
