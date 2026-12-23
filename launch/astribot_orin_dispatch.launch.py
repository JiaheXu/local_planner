"""RViz action relay -> sensor-aware planner -> C++ optimizer / PC base owner."""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler, OpaqueFunction
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def components(context):
    basic = LaunchConfiguration('basic_control').perform(context).lower() == 'true'
    ignore_lidar = LaunchConfiguration('ignore_lidar').perform(context).lower() == 'true'
    desktop_inputs = LaunchConfiguration('sensor_topics', default='robot').perform(context) == 'desktop'
    embedded_mpc = LaunchConfiguration('embedded_mpc', default='false').perform(context) == 'true'
    local, remote = '/astribot/local_planner', '/cocomatrix/local_planner'
    config_path = Path(LaunchConfiguration('planner_source').perform(context)) / 'config/astribot.yaml'
    if not config_path.is_file():
        raise FileNotFoundError(config_path)
    config = str(config_path)
    backend = Node(package='local_planner', executable='localPlanner',
        name='astribot_orin_mpc', output='screen',
        parameters=[config, {'pathFolder': str(config_path.parents[1] / 'paths')}],
        remappings=[('/scan', remote + '/scan'), ('/way_point', remote + '/way_point'),
                    ('/planner_cancel', remote + '/cancel'), ('/path', remote + '/path'),
                    ('/free_paths', remote + '/free_paths'), ('/mpc_request', remote + '/mpc_request'),
                    ('/mpc_result', remote + '/mpc_result')])
    planner = Node(executable='/usr/bin/python3',
        arguments=[PathJoinSubstitution([LaunchConfiguration('planner_source'),
                                        'python', 'orin_basic_coordinator.py' if basic else 'orin_dispatch_coordinator.py'])],
        name='astribot_orin_planner', output='screen', output_format='{line}',
        parameters=[config, {'dispatch': True, 'ignore_lidar': ignore_lidar,
                             'python_collision_checks_enabled': True, 'embedded_mpc': embedded_mpc,
                             'desktop_gripper_self_filter': desktop_inputs,
                             **({'planner_backend': 'mpc'} if embedded_mpc else {})}],
        remappings=[(local + '/' + suffix, remote + '/' + suffix) for suffix in
                    ('scan', 'obstacles', 'collision_hit', 'footprint_clearance', 'way_point', 'cancel', 'path', 'path_map', 'status',
                     'mpc_request', 'mpc_result')]
        + [('/cmd_vel', remote + ('/cmd_vel' if basic else '/cmd_vel_unleased')),
           ('/astribot_viz/goal_pose', remote + '/goal_pose'),
           ('/astribot/base/status', remote + '/owner_status'),
           ('/astribot_viz/goal_cancel', remote + '/goal_cancel')]
        + ([] if desktop_inputs else [
            ('/fast_lio/chassis/odometry', remote + '/chassis_odometry'),
            ('/sdk/astribot_lidar/front_scan', '/livox/lidar_front'),
            ('/sdk/astribot_lidar/back_scan', '/livox/lidar_back')]))
    nodes = [planner] if embedded_mpc else [backend, planner]
    if basic:
        nodes.append(Node(executable='/usr/bin/python3',
            arguments=[str(config_path.parents[1] / 'python/orin_goal_coordinator.py')],
            name='astribot_global_planner', output='screen',
            parameters=[config],
            remappings=[] if desktop_inputs else [
                ('/fast_lio/chassis/odometry', remote + '/chassis_odometry')]))
    handlers = [RegisterEventHandler(OnProcessExit(target_action=node,
        on_exit=[EmitEvent(event=Shutdown(reason='Orin dispatch component exited'))])) for node in nodes]
    return [*handlers, *nodes]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('basic_control', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('ignore_lidar', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('sensor_topics', default_value='robot', choices=['robot', 'desktop']),
        DeclareLaunchArgument('embedded_mpc', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('planner_source', default_value='/home/astribot/ros2_ws/src/local_planner'),
        OpaqueFunction(function=components)])
