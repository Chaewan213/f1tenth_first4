"""Validate the standalone sources, installed ROS binaries and local tests."""
import argparse
from pathlib import Path
import shutil
import subprocess
import sys

from standalone_profile import LIDAR_SCRIPT, default_profile, read_profile


def check_lidar(home):
    path = home / LIDAR_SCRIPT
    if not path.is_file():
        raise SystemExit(f'STOP: original LiDAR script missing: {path}')
    interpreter = shutil.which('python3')
    subprocess.run([interpreter, '-c',
                    'import numpy, rclpy, ackermann_msgs.msg, sensor_msgs.msg'], check=True)
    compile(path.read_bytes(), str(path), 'exec')
    print('LiDAR original script:', path, flush=True)


def check_camera(camera):
    model = Path(camera['model_dir']).expanduser()
    for name in ('model.onnx', 'checkpoint.json', 'H_i2g.npy', 'ost.yaml'):
        if not (model / name).is_file():
            raise SystemExit(f'STOP: model file missing: {model / name}')
    if camera.get('backend') != 'onnx':
        raise SystemExit('STOP: select the camera YAML that was used for the ONNX standalone run')
    import cv2
    import onnxruntime
    if camera.get('model_device') == 'tensorrt':
        if not Path(camera['model_engine_path']).expanduser().is_file():
            raise SystemExit('STOP: configured TensorRT engine missing')
        import tensorrt


def main():
    home = Path.home()
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode', choices=('AUTO', 'LANE', 'GAP'), default='AUTO')
    parser.add_argument('--camera-params', type=Path, default=default_profile(home))
    args = parser.parse_args()
    profile = args.camera_params.expanduser().resolve()
    params = read_profile(profile, args.mode)
    executables = {}
    if args.mode != 'LANE':
        check_lidar(home)
    if args.mode != 'GAP':
        check_camera(params['lane_planner'])
        executables['race_control'] = ['mode_manager_node', 'tracker_node', 'safety_filter_node']
        executables['lane_planner'] = ['lane_planner_node']
        if args.mode == 'AUTO':
            executables['gap_planner'] = ['gap_planner_node']
        print('Camera and safety profile:', profile, flush=True)

    from ament_index_python.packages import get_package_prefix
    for package, names in executables.items():
        prefix = Path(get_package_prefix(package))
        for name in names:
            if not (prefix / 'lib' / package / name).is_file():
                raise SystemExit('STOP: executable missing: ' + name)
    nodes = set(subprocess.check_output(['ros2', 'node', 'list', '--no-daemon'], text=True).splitlines())
    conflicting = nodes & {'/lane_planner', '/tracker', '/mode_manager', '/gap_planner', '/wall_gap_pp',
                            '/safety_filter', '/c2_lidar_v9', '/hybrid_planner_node', '/c2_command_router',
                            '/fast_disparity_node_v4', '/fast_disparity_node_v5'}
    conflicting |= {name for name in nodes if name.startswith('/c2_transition/')}
    if conflicting:
        raise SystemExit('STOP: existing driving/test nodes: ' + ', '.join(sorted(conflicting)))
    here = Path(__file__).resolve().parent
    subprocess.run([sys.executable, '-m', 'pytest', str(here), '-q'], check=True)
    print('PREFLIGHT PASS: original controllers, ROS packages and tests.')


if __name__ == '__main__':
    main()
