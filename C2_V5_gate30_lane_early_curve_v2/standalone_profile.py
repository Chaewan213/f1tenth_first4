"""Load the Jetson standalone controller configuration without rewriting it."""
from pathlib import Path
import yaml

CONFIG_PATH = 'skeleton/src/f1tenth_first4/f1tenth_first4/race_bringup/config/race_params_lane_model.yaml'
LIDAR_SCRIPT = str(Path(__file__).resolve().with_name('fast_disparity_node_v5.py'))


def default_profile(home):
    return home / CONFIG_PATH


def read_profile(path, mode):
    if mode == 'GAP':
        return {}
    saved = yaml.safe_load(Path(path).read_text())
    required = {'safety_filter', 'lane_planner', 'tracker', 'mode_manager'}
    if mode == 'AUTO':
        required.add('gap_planner')
    blocks = {node: saved.get(node, {}).get('ros__parameters') for node in required}
    if not all(isinstance(params, dict) for params in blocks.values()):
        raise ValueError('Camera profile is missing ROS parameters for: ' +
                         ', '.join(sorted(node for node in blocks if not isinstance(blocks[node], dict))))
    return blocks
