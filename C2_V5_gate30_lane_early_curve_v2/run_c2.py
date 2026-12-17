"""Check required packages and supervise one C-2 launch session."""
import argparse
import fcntl
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.parameter import Parameter, parameter_value_to_python
from rclpy.signals import SignalHandlerOptions

from driving_policy import read_driving_settings
from standalone_profile import default_profile
from vehicle_graph import drive_graph_issue, mux_output


def live_parameters(node, node_name, names):
    client = node.create_client(GetParameters, f'/{node_name}/get_parameters')
    try:
        if not client.wait_for_service(timeout_sec=1.0):
            raise RuntimeError(f'Parameter service unavailable for {node_name}')
        request = GetParameters.Request(names=names)
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=1.0)
        if not future.done() or not future.result():
            raise RuntimeError(f'No parameter response from {node_name}')
        return [parameter_value_to_python(value) for value in future.result().values]
    finally:
        node.destroy_client(client)


def check_manual_priority(node, settings):
    topics = [f'topics.{name}.{field}' for name in ('navigation', 'joystick')
              for field in ('topic', 'priority', 'timeout')]
    drive, drive_priority, drive_timeout, teleop, teleop_priority, teleop_timeout = live_parameters(
        node, 'ackermann_mux', topics)
    if (drive not in ('drive', '/drive') or teleop not in ('teleop', '/teleop')
            or type(drive_priority) is not int or type(teleop_priority) is not int
            or teleop_priority <= drive_priority
            or drive_timeout != 0.2 or teleop_timeout != 0.2):
        raise RuntimeError('Live mux configuration differs from the reviewed drive and teleop policy')
    manual, automatic = live_parameters(
        node, 'joy_teleop', ['human_control.deadman_buttons', 'autonomous_control.deadman_buttons'])
    if list(manual or []) != [settings.manual_button] or list(automatic or []) != [settings.autonomous_button]:
        raise RuntimeError('Live joy_teleop deadman buttons do not match the reviewed profile')


def preflight_vehicle(node, mode, stop):
    required = ['/scan', '/odom']
    if mode != 'GAP':
        required.append('/flir_camera/image_raw')
    deadline = time.monotonic() + 5.0
    missing = required
    issue = None
    while not stop[0] and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        missing = [topic for topic in required if node.count_publishers(topic) != 1]
        issue = drive_graph_issue(node, active=False)
        if not issue and not missing:
            return mux_output(node)
    raise RuntimeError(f'Vehicle graph preflight failed: {issue or "sensor publishers"}; check {missing}')


def confirm_stop(node, endpoint, action):
    outputs = {}
    for topic in ('/drive', endpoint):
        node.create_subscription(
            AckermannDriveStamped, topic,
            lambda msg, topic=topic: outputs.update(
                {topic: (time.monotonic(), msg.drive.speed)}), 10)
    client = node.create_client(SetParameters, '/c2_transition/c2_command_router/set_parameters')
    if not client.wait_for_service(timeout_sec=1.0):
        return False
    request = SetParameters.Request()
    request.parameters = [Parameter('stop_requested', value=True).to_parameter_msg()]
    requested = time.monotonic()
    future = client.call_async(request)
    deadline = requested + 2.0
    while action.poll() is None and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        if not future.done():
            continue
        answer = future.result()
        if not answer or not answer.results or not answer.results[0].successful:
            return False
        if len(outputs) == 2 and all(
                stamp >= requested and speed == 0.0 for stamp, speed in outputs.values()):
            return True
    return False


def end_launch(action):
    if action.poll() is None:
        action.send_signal(signal.SIGINT)
    try:
        action.wait(timeout=15)
    except subprocess.TimeoutExpired:
        os.killpg(action.pid, signal.SIGTERM)
        action.wait(timeout=5)


def run(args, folder):
    stop = [False]
    def on_signal(signum, frame):
        stop[0] = True
    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, on_signal)
    profile = str(args.camera_params.expanduser().resolve())
    subprocess.run([sys.executable, str(folder / 'preflight.py'), '--mode', args.mode,
                    '--camera-params', profile], check=True)
    if stop[0] or args.preflight_only and not args.drive:
        return 0

    environment = os.environ.copy()
    environment.update(args.speed_overrides)
    environment.pop('C2_DRIVING_PREFLIGHT', None)
    node, endpoint, action = None, None, None
    if args.drive:
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    try:
        if args.drive:
            settings = read_driving_settings(folder / 'driving_tuning.yaml')
            node = rclpy.create_node('c2_run_supervisor')
            endpoint = preflight_vehicle(node, args.mode, stop)
            check_manual_priority(node, settings)
            environment['C2_DRIVING_PREFLIGHT'] = 'passed'
            print(f'VEHICLE PREFLIGHT PASS: mux output {endpoint}', flush=True)
        if args.preflight_only or stop[0]:
            return 0
        action = subprocess.Popen(
            ['ros2', 'launch', str(folder / 'c2.launch.py'), f'mode:={args.mode}',
             f'driving:={str(args.drive).lower()}', f'camera_params:={profile}'],
            env=environment, start_new_session=True)
        while not stop[0] and action.poll() is None:
            time.sleep(0.1)
        if not stop[0]:
            return action.returncode
        if args.drive:
            if not confirm_stop(node, endpoint, action):
                print('STOP: a zero-speed command from the mux could not be observed.',
                      file=sys.stderr, flush=True)
                return 1
            print('Observed a zero-speed command at the mux output.', flush=True)
        return 0
    finally:
        try:
            if action is not None:
                end_launch(action)
        finally:
            if node is not None:
                node.destroy_node()
            if args.drive:
                rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode', choices=('AUTO', 'LANE', 'GAP'), default='AUTO')
    parser.add_argument('--drive', action='store_true', help='enable the vehicle output after preflight')
    parser.add_argument('--preflight-only', action='store_true')
    parser.add_argument('--camera-params', type=Path, default=default_profile(Path.home()))
    defaults = {
        'lane-straight': 1.0,
        'lane-curve': 1.0,
        'gap-straight': 8500.0 / 4614.0,
        'gap-curve': 8500.0 / 4614.0,
    }
    for option, default in defaults.items():
        parser.add_argument('--' + option, type=float, default=default, metavar='MPS')
    args = parser.parse_args()
    args.speed_overrides = {}
    for option in defaults:
        name = option.replace('-', '_')
        speed = getattr(args, name)
        if not math.isfinite(speed) or speed <= 0:
            parser.error(option + ' must be finite and positive')
        args.speed_overrides['C2_GATE30_' + name.upper()] = str(speed)

    lane_max = max(args.lane_straight, args.lane_curve)
    gap_max_erpm = max(args.gap_straight, args.gap_curve) * 4614.0
    if not math.isfinite(gap_max_erpm):
        parser.error('GAP speed is out of range')
    args.speed_overrides.update(
        C2_GATE30_LANE_SPEED=str(lane_max),
        C2_GATE30_GAP_FAST_ERPM=str(gap_max_erpm),
        C2_GATE30_GAP_AVOID_ERPM=str(min(3100.0, gap_max_erpm)),
        C2_GATE30_GAP_MSB_ERPM='4500.0',
    )
    folder = Path(__file__).resolve().parent
    try:
        with (Path.home() / '.c2_transition_run.lock').open('a') as lock:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            return run(args, folder)
    except (BlockingIOError, OSError, RuntimeError, ValueError, subprocess.CalledProcessError) as exc:
        print(f'STOP: {exc}', file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
