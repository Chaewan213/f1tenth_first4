from importlib.util import module_from_spec, spec_from_file_location
import io
from pathlib import Path
import sys
from types import ModuleType, SimpleNamespace

import pytest

from mode_selection import ModeSelection
from relay_core import CommandInput, Plan


def load(filename):
    spec = spec_from_file_location('under_test', Path(__file__).with_name(filename))
    module = module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def install_stubs(monkeypatch, packages):
    for name, members in packages.items():
        module = ModuleType(name)
        vars(module).update(members)
        monkeypatch.setitem(sys.modules, name, module)


class Drive:
    def __init__(self, speed=0.0, steer=0.0, second=1):
        self.header = SimpleNamespace(stamp=SimpleNamespace(sec=second, nanosec=0))
        self.drive = SimpleNamespace(speed=speed, steering_angle=steer,
                                     acceleration=0.7, jerk=-0.4, steering_angle_velocity=0.2)


@pytest.fixture
def router(monkeypatch):
    install_stubs(monkeypatch, {
        'rclpy': {}, 'rclpy.node': {'Node': object},
        'rclpy.qos': {'qos_profile_sensor_data': object()},
        'ackermann_msgs.msg': {'AckermannDriveStamped': Drive},
        'race_msgs.msg': {'LocalPlan': object}, 'sensor_msgs.msg': {'Joy': object},
        'std_msgs.msg': {'String': SimpleNamespace},
    })
    module = load('command_router.py')
    now = [1.0]
    monkeypatch.setattr(module.time, 'monotonic', lambda: now[0])
    node = module.CommandRouter.__new__(module.CommandRouter)
    node.driving, node.stopping = False, False
    node.command_timeout = .2
    node.selection = ModeSelection('AUTO', .3, .55, .30, 2)
    node.commands = {'GAP': CommandInput(), 'LANE': CommandInput()}
    node.plans = {'GAP': None, 'LANE': None}
    node.gap_first = False
    node.lane_filtered = CommandInput()
    node.safety_topic = module.SAFETY_STATUS
    node.safety_rx, node.safety_state = now[0], 'OK'
    messages = []
    node.publisher = SimpleNamespace(publish=lambda _: None)
    node.vehicle = SimpleNamespace(publish=messages.append)
    node.mode_pub = node.status_pub = SimpleNamespace(publish=lambda _: None)
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: None))
    node.get_parameter = lambda _: SimpleNamespace(value=False)
    node.count_publishers = lambda _: 1
    node.get_logger = lambda: SimpleNamespace(info=lambda _: None)
    node.log, node.writer, node.previous, node.last_log = io.StringIO(), None, None, 0.0
    node.last_active = None
    node.switch_speed = float('inf')
    node.switch_hold = 0.40
    node.switch_until = 0.0
    node.curving = False
    node.speed_profiles = {mode: (float('inf'), float('inf')) for mode in ('GAP', 'LANE')}
    node.lane_to_gap = node.gap_to_lane = 0
    return node, now, messages


def test_relay_preserves_messages_across_both_handoffs(router):
    node, time, messages = router
    gap, lane = Drive(1.41, .32), Drive(.57, -.25)
    node.commands['GAP'].update(time[0], gap)
    node.commands['LANE'].update(time[0], lane)
    node.tick()
    assert messages[-1] is gap
    node.on_filtered(lane)
    for step, lane_conf, gap_conf, expected in (
        (.02, .8, .0, gap), (.04, .8, .0, lane),
        (.06, .03, .99, lane), (.08, .03, .99, gap),
    ):
        time[0] = 1 + step
        node.plans = {'LANE': Plan(time[0], lane_conf, True), 'GAP': Plan(time[0], gap_conf, True)}
        node.tick()
        assert messages[-1] is expected
    assert node.gap_to_lane == node.lane_to_gap == 1


def test_gap_preserves_original_stop_and_ignores_camera_aeb_but_expires_stale_input(router):
    node, time, messages = router
    stop = Drive(0., .22)
    node.commands['GAP'].update(time[0], stop)
    node.tick()
    assert messages[-1] is stop
    moving = Drive(1.41, .32, 2)
    node.commands['GAP'].update(time[0], moving)
    node.safety_state = 'AEB'
    node.tick()
    assert messages[-1] is moving
    time[0] = 1.21
    node.safety_state, node.safety_rx = 'OK', time[0]
    node.tick()
    assert messages[-1].drive.speed == 0 and messages[-1] is not moving


def test_lane_aeb_blocks_positive_camera_and_cannot_switch_to_gap_while_braking(router):
    node, time, messages = router
    node.selection.mode = 'LANE'
    node.commands['LANE'].update(time[0], Drive(1.0, -.2))
    node.commands['GAP'].update(time[0], Drive(1.6, .3))
    node.on_filtered(Drive(1.0, -.2))
    node.safety_state = 'AEB'
    for i in (1, 2, 3):
        time[0] = 1 + .02*i
        node.plans = {'LANE': Plan(time[0], .1, True), 'GAP': Plan(time[0], 1., True)}
        node.tick()
        assert messages[-1].drive.speed == 0
        assert node.selection.mode == 'LANE'
    assert 'safety_AEB' in node.log.getvalue()


def test_gap_stops_when_rb_is_released(router, monkeypatch):
    node, now, messages = router
    monkeypatch.setitem(node.stop_reason.__func__.__globals__, 'drive_graph_issue',
                        lambda node, active: None)
    node.driving = True
    node.deadman = SimpleNamespace(allowed=lambda _: False)
    node.commands['GAP'].update(now[0], Drive(1.6, .3))
    node.tick()
    assert messages[-1].drive.speed == 0
    assert 'autonomous_deadman_inactive' in node.log.getvalue()


def test_replayed_and_invalid_commands_are_not_forwarded():
    source = CommandInput()
    original = Drive(1.5, .25, 10)
    source.update(1.0, original)
    source.update(1.1, Drive(.6, .2, 9))
    source.update(1.15, original)
    assert source.get(1.21, .2) is None
    source.update(1.22, Drive(1.1, .2, 11))
    source.update(1.23, Drive(float('nan'), .2, 12))
    assert source.get(1.24, .2) is None


def test_launch_uses_direct_lidar_and_original_camera_params(tmp_path, monkeypatch):
    class Config:
        def __init__(self, name):
            self.name = name
        def perform(self, context):
            return context[self.name]

    def action(**kwargs):
        return kwargs

    install_stubs(monkeypatch, {
        'launch': {'LaunchDescription': list},
        'launch.actions': {'ExecuteProcess': action, 'OpaqueFunction': action,
                           'DeclareLaunchArgument': lambda *args, **kwargs: (args, kwargs)},
        'launch.substitutions': {'LaunchConfiguration': Config},
        'launch_ros.actions': {'Node': action},
    })
    module = load('c2.launch.py')
    monkeypatch.setattr(Path, 'home', lambda: tmp_path)
    monkeypatch.setenv('C2_DRIVING_PREFLIGHT', 'passed')
    profile = tmp_path / 'camera.yaml'
    import yaml
    config = {
        'lane_planner': {'backend': 'onnx', 'speed_limit': .92},
        'tracker': {'lane': {'v_max': 1.4}, 'max_steering_angle': .41},
        'mode_manager': {'lane_conf_low': .28},
        'gap_planner': {'corridor_side_max': .8},
        'safety_filter': {'enable_aeb': True, 'max_speed': 3.0},
    }
    profile.write_text(yaml.safe_dump({k: {'ros__parameters': v} for k, v in config.items()}))
    context = {'mode': 'AUTO', 'driving': 'true', 'camera_params': str(profile)}
    actions = module.make_actions(context)
    nodes = {item['name']: item for item in actions if 'name' in item}
    for name in ('mode_manager', 'gap_planner'):
        assert nodes[name]['parameters'][0] == config[name]
    assert nodes['lane_planner']['parameters'][0] == {'backend': 'onnx', 'speed_limit': 1.0}
    assert nodes['tracker']['parameters'][0] == {'lane': {'v_max': 1.0}, 'max_steering_angle': .41}
    assert nodes['mode_manager']['parameters'][1] == {'force_mode': 'LANE'}
    assert nodes['tracker']['remappings'] == [('/drive_raw', '/c2_transition/camera_cmd')]
    assert nodes['safety_filter']['remappings'][:2] == [
        ('/drive_raw', '/c2_transition/camera_cmd'), ('/drive', '/c2_transition/lane_filtered_cmd')]
    assert ('/safety/status', '/safety/status') in nodes['safety_filter']['remappings']
    assert nodes['safety_filter']['parameters'][0] == {'enable_aeb': True, 'max_speed': 1.0}
    assert any('/c2_transition/vehicle_cmd:=/drive' in item.get('cmd', []) for item in actions)
    assert any(item.get('cmd') == ['python3', str(__import__('pathlib').Path(__file__).resolve().with_name('fast_disparity_node_v5.py')),
                                  '--ros-args', '-r', '/drive:=/c2_transition/lidar_cmd']
               for item in actions)
    gap = module.make_actions({**context, 'mode': 'GAP', 'driving': 'false'})
    assert not any(item.get('name') in ('lane_planner', 'tracker') for item in gap)
    assert not any(item.get('name') == 'safety_filter' for item in gap)
    assert any('/c2_transition/vehicle_cmd:=/c2_transition/filtered_cmd' in item.get('cmd', [])
               for item in gap)
    lane = module.make_actions({**context, 'mode': 'LANE'})
    assert not any(item.get('cmd', [None])[0] == 'python3' for item in lane)
    assert not any(item.get('name') == 'gap_planner' for item in lane)
    assert next(item for item in lane if item.get('name') == 'safety_filter')['parameters'][0]['max_speed'] == 1.0
