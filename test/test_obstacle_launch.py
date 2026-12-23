"""Explicit Orin obstacle mode has no implicit live side effects."""
from pathlib import Path
import subprocess

ROOT=Path(__file__).resolve().parents[1]


def test_obstacle_and_no_obstacle_modes_preview_without_environment_or_nodes():
    script=str(ROOT/'scripts/run_orin_dispatch.sh')
    for option,flag in [('--avoid-obstacles','ignore_lidar:=false'),('--ignore-lidar','ignore_lidar:=true')]:
        result=subprocess.run(['bash',script,option,'--basic-control','--dry-run'],capture_output=True,text=True)
        assert result.returncode==0,result.stderr
        assert flag in result.stdout and 'basic_control:=true' in result.stdout
    for options in [[],['--avoid-obstacles','--ignore-lidar']]:
        result=subprocess.run(['bash',script,*options,'--dry-run'],capture_output=True)
        assert result.returncode==2


def test_orin_launch_exposes_mode_and_native_front_cloud():
    import importlib.util
    from launch import LaunchContext
    spec=importlib.util.spec_from_file_location('obstacle_launch',ROOT/'launch/astribot_orin_dispatch.launch.py')
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    context=LaunchContext()
    context.launch_configurations.update(basic_control='true',ignore_lidar='false',
        planner_source=str(ROOT))
    nodes=module.components(context)
    from launch_ros.actions import Node
    from launch.utilities import perform_substitutions
    planner_nodes=[n for n in nodes if isinstance(n,Node)]
    assert len(planner_nodes) == 3  # External MPC, local planner and global planner.
    planner=planner_nodes[1]
    planner._perform_substitutions(context)
    remaps=dict(planner.expanded_remapping_rules)
    assert '/cocomatrix/local_planner/navigate' not in remaps
    assert remaps['/sdk/astribot_lidar/front_scan']=='/livox/lidar_front'
    assert remaps['/sdk/astribot_lidar/back_scan']=='/livox/lidar_back'
    import yaml
    params=yaml.safe_load((ROOT/'config/astribot.yaml').read_text())
    assert params['/astribot_orin_coordinator']['ros__parameters']['collision_lidar']=='both'
    assert params['/astribot_orin_planner']['ros__parameters']['collision_lidar']=='both'
    assert remaps['/astribot/local_planner/obstacles']=='/cocomatrix/local_planner/obstacles'
    assert remaps['/fast_lio/chassis/odometry']=='/cocomatrix/local_planner/chassis_odometry'

    context.launch_configurations.update(sensor_topics='desktop', embedded_mpc='true')
    desktop = [n for n in module.components(context) if isinstance(n, Node)]
    assert len(desktop) == 2
    for node in desktop:
        node._perform_substitutions(context)
        from launch.substitutions import TextSubstitution
        assert [str(ROOT/'config/astribot.yaml')] in [
            [part.text for part in arg if isinstance(part, TextSubstitution)] for arg in node.cmd]
    assert {n.node_name.rsplit('/', 1)[-1] for n in desktop} == {'astribot_orin_planner', 'astribot_global_planner'}
    assert '/sdk/astribot_lidar/back_scan' not in dict(desktop[0].expanded_remapping_rules)


def test_shadow_launch_only_starts_coordinator_and_mpc():
    import runpy
    from launch_ros.actions import Node
    launch = runpy.run_path(str(ROOT/'launch/astribot_orin_shadow.launch.py'))
    nodes = [action for action in launch['generate_launch_description']().entities
             if isinstance(action, Node)]
    assert len(nodes) == 2


def test_nodes_use_tuned_yaml_in_shadow(tmp_path, monkeypatch):
    import pytest
    import rclpy
    import yaml
    from goal_action_server import tracking_pose
    from local_planner_interfaces.action import FollowWaypointRoute
    from orin_basic_coordinator import BasicPlanner
    from orin_goal_coordinator import GoalCoordinator

    config = yaml.safe_load((ROOT/'config/astribot.yaml').read_text())
    config['/**']['ros__parameters'].update(goal_position_tolerance_m=.012, goal_yaw_tolerance_rad=.025,
        chassis_clearance_m=.34, lidar_obstacle_radius_m=.02, goal_ready_timeout_s=2., blocked_window_s=1.)
    config['/astribot_global_planner']['ros__parameters'].update(route_entry_step_m=.50,
                                                                 route_entry_radius_m=.10,
                                                                 waypoint_handoff_position_m=.12,
                                                                 waypoint_handoff_yaw_rad=.18)
    path = tmp_path/'tuned.yaml'
    path.write_text(yaml.safe_dump(config))
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_DOMAIN_ID', '223')
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path/'logs'))
    rclpy.init(args=['--ros-args', '--params-file', str(path)])
    nodes = []
    try:
        global_node = GoalCoordinator()
        nodes.append(global_node)
        local = BasicPlanner(cli_args=['--ros-args', '-r', '__node:=astribot_orin_planner'])
        nodes.append(local)
        assert not local.dispatch
        assert global_node.navigation.handoff_position == .12
        assert global_node.navigation.handoff_yaw == .18
        assert local.chassis_clearance_m == pytest.approx(.36)
        assert local.ready_timeout == global_node.navigation.ready_timeout == 2.
        assert local.session.blocked_window == 1.
        local.sequence.begin((0., 0.), 0., concurrent_yaw=True)
        assert not local.sequence.update((.02, 0., .01))[2]
        assert not local.sequence.update((.01, 0., .03))[2]
        assert local.sequence.update((.01, 0., .02))[2]
        stamp = global_node.get_clock().now().to_msg()
        route = global_node.navigation.make_route(FollowWaypointRoute.Goal(
            poses=[tracking_pose((x, 0., 0.), stamp) for x in (0., 1.)], target_index=1))
        route.start((0., .11, 0.))
        assert route.final and route.target_waypoint == 2
        route.start((-1., 0., 0.))
        assert route.command_target((-1., 0., 0.)) == ((-.5, 0., 0.), True)
        route.start((0., .10, 0.))
        assert not route.final and route.target_waypoint == 1
        route.observe((0., 0., 0.))
        route.advance((0., 0., 0.))
        route.observe((.5, .05, 0.))
        route.observe((.5, .25, 0.))
        assert route.remaining == pytest.approx((.5**2 + .25**2)**.5)
    finally:
        for node in reversed(nodes):
            node.destroy_node()
        rclpy.try_shutdown()
