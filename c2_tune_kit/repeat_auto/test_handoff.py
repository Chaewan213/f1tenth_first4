"""c2_tune: GAP->LANE 인계 보호 시험 (ROS 없이)."""
import io
import math
from types import SimpleNamespace

import pytest

from handoff import HandoffGuard, HandoffSettings
from mode_selection import ModeSelection
from relay_core import CommandInput, Plan
from test_relay import Drive, install_stubs, load


def test_settings_from_env_defaults_off_and_limits():
    assert HandoffSettings.from_env({}) == HandoffSettings()
    assert HandoffSettings.from_env({'C2_HANDOFF_GUARD': '0'}) is None
    s = HandoffSettings.from_env({'C2_HANDOFF_MAX_DIFF': '0.3', 'C2_HANDOFF_BLEND_SPEED': '0.8'})
    assert (s.max_diff, s.blend_speed) == (0.3, 0.8)
    with pytest.raises(ValueError):
        HandoffSettings.from_env({'C2_HANDOFF_BLEND_RATE': '50'})


def test_entry_waits_for_aligned_steering_then_falls_back_after_timeout():
    g = HandoffGuard(HandoffSettings(max_diff=0.2, timeout=1.0))
    assert g.lane_entry_allowed(0.0, 'GAP', False, 0.36, 0.0)          # 인계 조건 아님 → 간섭 없음
    assert not g.lane_entry_allowed(0.1, 'GAP', True, -0.36, 0.03)     # v4 오른쪽 끝, 카메라 직진 → 대기
    assert g.state == 'wait'
    assert not g.lane_entry_allowed(1.05, 'GAP', True, -0.36, 0.03)
    assert g.lane_entry_allowed(1.1, 'GAP', True, -0.36, 0.03)         # 1.0 s 지나면 넘김
    assert g.state == 'fallback'
    g2 = HandoffGuard(HandoffSettings())
    assert g2.lane_entry_allowed(0.0, 'GAP', True, 0.10, -0.05)        # 차이 0.15 rad → 바로 허용
    assert g2.state == 'aligned'
    assert g2.lane_entry_allowed(0.0, 'LANE', True, 0.36, -0.36)       # LANE 상태에선 간섭 없음


def test_blend_limits_rate_and_speed_only_after_gap_to_lane():
    g = HandoffGuard(HandoffSettings(blend_time=0.8, blend_rate=1.2, blend_speed=0.7))
    now = 0.0
    assert g.shape(now, 'GAP', None, -0.36, 1.7)[:2] == (-0.36, 1.7)    # GAP 은 그대로
    outs = []
    for k in range(1, 50):                                             # 25 ms 마다, 카메라는 0.03 rad
        now = k * 0.025
        prev = 'GAP' if k == 1 else 'LANE'
        outs.append(g.shape(now, 'LANE', prev, 0.03, 1.0))
    steers = [o[0] for o in outs]
    rates = [abs(b - a) / 0.025 for a, b in zip([-0.36] + steers, steers)]
    assert max(rates) <= 1.2 + 1e-9
    assert outs[0][1] == 0.7 and outs[-1][1] == 1.0                     # 0.8 s 동안만 감속
    assert math.isclose(steers[-1], 0.03)
    assert g.shape(now + 0.025, 'GAP', 'LANE', 0.3, 1.7)[:2] == (0.3, 1.7)   # LANE->GAP 은 그대로
    assert g.shape(now + 0.05, 'STOP', 'GAP', 0.0, 0.0)[:2] == (0.0, 0.0)


@pytest.fixture
def guarded(monkeypatch):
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
    node.gap_first, node.pending_gap, node.filtered_speed = False, None, None
    node.safety_rx, node.safety_state = now[0], 'OK'
    messages = []
    node.publisher = SimpleNamespace(publish=messages.append)
    node.mode_pub = node.status_pub = SimpleNamespace(publish=lambda _: None)
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: None))
    node.get_parameter = lambda _: SimpleNamespace(value=False)
    node.count_publishers = lambda _: 1
    node.get_logger = lambda: SimpleNamespace(info=lambda _: None)
    node.log, node.writer, node.previous, node.last_log = io.StringIO(), None, None, 0.0
    node.last_active = None
    node.lane_to_gap = node.gap_to_lane = 0
    node.guard = HandoffGuard(HandoffSettings(max_diff=0.2, timeout=0.2, blend_time=0.2,
                                              blend_rate=1.2, blend_speed=0.7))
    return node, now, messages


def run(node, now, messages, gap, lane, t, lane_conf=.8, gap_conf=0.):
    now[0] = t
    sec = int(round(t * 1000))
    node.commands['GAP'].update(t, Drive(gap[0], gap[1], sec))
    node.commands['LANE'].update(t, Drive(lane[0], lane[1], sec))
    node.plans = {'LANE': Plan(t, lane_conf, True), 'GAP': Plan(t, gap_conf, True)}
    node.safety_rx = t
    node.tick()
    return messages[-1]


def test_router_waits_while_v4_is_at_full_lock_then_blends(guarded):
    node, now, messages = guarded
    node.gap_first = True
    out = run(node, now, messages, (1.7, -0.36), (1.0, 0.03), 1.000)
    assert out.drive.steering_angle == -0.36                           # GAP
    for k in range(1, 8):                                              # 0.175 s: 조향 차이 0.39 → 대기
        out = run(node, now, messages, (1.7, -0.36), (1.0, 0.03), 1.0 + 0.025 * k)
        assert out.drive.steering_angle == -0.36 and node.selection.mode == 'GAP'
    for k in range(8, 20):                                             # 0.2 s 대기 뒤 넘김 + 완화
        out = run(node, now, messages, (1.7, -0.36), (1.0, 0.03), 1.0 + 0.025 * k)
        if node.selection.mode == 'LANE':
            break
    assert node.selection.mode == 'LANE'
    assert abs(out.drive.steering_angle - (-0.36)) <= 1.2 * 0.025 + 1e-9   # 한 틱에 0.03 rad 이하로만 변함
    assert out.drive.speed == 0.7


def test_router_hands_over_immediately_when_steering_agrees(guarded):
    node, now, messages = guarded
    node.gap_first = True
    run(node, now, messages, (1.7, 0.05), (1.0, 0.02), 1.000)
    for k in range(1, 4):
        out = run(node, now, messages, (1.7, 0.05), (1.0, 0.02), 1.0 + 0.025 * k)
    assert node.selection.mode == 'LANE'
    assert abs(out.drive.steering_angle - 0.02) < 0.031 and out.drive.speed == 0.7
