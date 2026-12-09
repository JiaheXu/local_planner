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
    assert len(planner_nodes) == 2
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


def test_shadow_launch_only_starts_coordinator_and_mpc():
    import runpy
    from launch_ros.actions import Node
    launch = runpy.run_path(str(ROOT/'launch/astribot_orin_shadow.launch.py'))
    nodes = [action for action in launch['generate_launch_description']().entities
             if isinstance(action, Node)]
    assert len(nodes) == 2
