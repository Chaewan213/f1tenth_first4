"""Launch repeating automatic handoffs or a fixed-mode trial."""
import os
from pathlib import Path
from runpy import run_path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


LANE_SPEED = 1.0


def make_actions(context):
    mode = LaunchConfiguration('mode').perform(context)
    if mode not in ('AUTO', 'GAP', 'LANE'):
        raise ValueError('Select AUTO, GAP or LANE')
    driving = LaunchConfiguration('driving').perform(context) == 'true'
    if driving and os.environ.get('C2_DRIVING_PREFLIGHT') != 'passed':
        raise RuntimeError('Use run_c2.sh --drive to check the vehicle graph')
    home = Path.home()
    here = Path(__file__).resolve().parent
    profile = run_path(str(here / 'standalone_profile.py'))
    path = Path(LaunchConfiguration('camera_params').perform(context)).expanduser()
    params = profile['read_profile'](path, mode)
    if driving and mode != 'GAP' and params['safety_filter'].get('enable_aeb') is not True:
        raise ValueError('Driving requires AEB in the vehicle profile')
    lane_python = str(home / 'venvs/lane_onnx/bin/python')
    actions = []

    if mode == 'AUTO':
        actions.append(Node(package='gap_planner', executable='gap_planner_node', name='gap_planner',
                            parameters=[params['gap_planner']], output='screen'))
    if mode != 'GAP':
        lane_speed = float(os.environ.get('C2_GATE30_LANE_SPEED', LANE_SPEED))
        camera = {**params['lane_planner'], 'speed_limit': lane_speed}
        tracker = params['tracker']
        tracker = {**tracker, 'lane': {**tracker.get('lane', {}), 'v_max': lane_speed}}
        safety = params['safety_filter']
        safety = {**safety, 'max_speed': min(float(safety.get('max_speed', 3.0)), lane_speed)}
        actions.append(Node(package='race_control', executable='safety_filter_node', name='safety_filter',
                            namespace='c2_transition', output='screen', parameters=[safety],
                            remappings=[('/drive_raw', '/c2_transition/camera_cmd'),
                                        ('/drive', '/c2_transition/lane_filtered_cmd'),
                                        ('/safety/status', '/safety/status' if driving else '/c2_transition/safety_status')]))
        actions.extend([
            Node(executable=str(here / 'trial_camera.py'), name='lane_planner',
                 prefix=lane_python, parameters=[camera], output='screen'),
            Node(package='race_control', executable='mode_manager_node', name='mode_manager',
                 parameters=[params['mode_manager'], {'force_mode': 'LANE'}], output='screen'),
            Node(package='race_control', executable='tracker_node', name='tracker',
                 parameters=[tracker], output='screen',
                 remappings=[('/drive_raw', '/c2_transition/camera_cmd')]),
        ])
    if mode != 'LANE':
        lidar_args = ['-r', '/drive:=/c2_transition/lidar_cmd']
        for key, param in (
            ('GAP_FAST_ERPM', 'fast_erpm'),
            ('GAP_AVOID_ERPM', 'avoid_erpm'),
            ('GAP_MSB_ERPM', 'max_steer_boost_erpm'),
        ):
            value = os.environ.get('C2_GATE30_' + key)
            if value is not None:
                lidar_args.extend(['-p', f'{param}:={value}'])
        actions.append(ExecuteProcess(
            cmd=['python3', str(home / profile['LIDAR_SCRIPT']), '--ros-args',
                 *lidar_args], output='screen'))

    output = '/drive' if driving else '/c2_transition/filtered_cmd'
    router_args = ['-r', '__ns:=/c2_transition', '-p', f'requested_mode:={mode}',
                   '-r', f'/c2_transition/vehicle_cmd:={output}']
    if driving:
        router_args += ['-p', 'driving:=true']
    actions.append(ExecuteProcess(cmd=[lane_python, str(here / 'command_router.py'),
                                       '--ros-args', *router_args], output='screen'))
    return actions


def generate_launch_description():
    here = Path(__file__).resolve().parent
    default_profile = run_path(str(here / 'standalone_profile.py'))['default_profile']
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='AUTO', choices=['AUTO', 'GAP', 'LANE']),
        DeclareLaunchArgument('driving', default_value='false', choices=['false', 'true']),
        DeclareLaunchArgument('camera_params', default_value=str(default_profile(Path.home()))),
        OpaqueFunction(function=make_actions),
    ])
