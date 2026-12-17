"""c2_tune: 막힘 후진 복구 시험 (ROS 없이)."""
import pytest

from recovery import ReverseRecovery, ReverseSettings
from relay_core import Plan
from test_handoff import guarded, run  # noqa: F401  (pytest fixture 재사용)


def test_settings_from_env():
    assert ReverseSettings.from_env({}) is None                     # 기본 꺼짐
    assert ReverseSettings.from_env({'C2_REVERSE': '0'}) is None
    assert ReverseSettings.from_env({'C2_REVERSE': '1'}) == ReverseSettings()
    assert ReverseSettings.from_env({'C2_REVERSE': '1', 'C2_REVERSE_SPEED': '0.5'}).reverse_speed == 0.5
    with pytest.raises(ValueError):
        ReverseSettings.from_env({'C2_REVERSE': '1', 'C2_REVERSE_DIST': '2'})


def step(r, t, **kw):
    args = dict(eligible=True, odom_v=0.0, pushing=True, gap_steer=-0.36)
    args.update(kw)
    return r.update(t, args['eligible'], args['odom_v'], args['pushing'], args['gap_steer'])


def test_reverses_after_stuck_time_with_escape_steering_then_pauses_and_resumes():
    r = ReverseRecovery(ReverseSettings(stuck_time=1.0, reverse_time=0.8, reverse_dist=0.25,
                                        reverse_speed=0.45, reverse_steer=0.30, pause_time=0.3))
    t = 0.0
    while t < 0.975:
        assert step(r, t) is None
        t += 0.025
    out = step(r, 1.0)
    assert out == (-0.45, 0.30)          # v4 가 오른쪽(-)으로 빠지려 함 → 후진 조향은 왼쪽(+)
    t = 1.0
    while r.state == 'reverse':
        t += 0.025
        out = step(r, t, odom_v=-0.40)
    assert r.state == 'pause' and out == (0.0, 0.0)
    assert t - 1.0 <= 0.8 + 1e-9         # 0.25 m 또는 0.8 s 중 먼저
    while r.state == 'pause':
        t += 0.025
        out = step(r, t, odom_v=0.0)
    assert out is None and r.state == 'idle'


def test_no_reverse_when_moving_or_not_pushing_or_ineligible():
    r = ReverseRecovery(ReverseSettings(stuck_time=0.5))
    for k in range(60):
        t = k * 0.025
        assert step(r, t, odom_v=0.6) is None                 # 움직이는 중
    for k in range(60, 120):
        t = k * 0.025
        assert step(r, t, pushing=False) is None              # 카메라 정지 등 "가려는" 상태 아님
    for k in range(120, 180):
        t = k * 0.025
        assert step(r, t, eligible=False) is None             # RB 놓음
    assert r.state == 'idle'


def test_releasing_rb_aborts_reverse_and_attempts_are_limited():
    r = ReverseRecovery(ReverseSettings(stuck_time=0.5, max_attempts=2, window=20.0,
                                        reverse_time=0.2, pause_time=0.1))
    t, starts = 0.0, 0
    while t < 10.0:
        before = r.state
        step(r, t)
        if before != 'reverse' and r.state == 'reverse':
            starts += 1
        t += 0.025
    assert starts == 2 and r.state == 'giveup'
    r2 = ReverseRecovery(ReverseSettings(stuck_time=0.5))
    t = 0.0
    while r2.state != 'reverse':
        step(r2, t)
        t += 0.025
    assert step(r2, t, eligible=False) is None and r2.state == 'idle'


def test_router_reverses_when_aeb_holds_car_against_obstacle(guarded):
    node, now, messages = guarded
    node.recovery = ReverseRecovery(ReverseSettings(stuck_time=0.5))
    node.gap_first = True
    node.safety_state = 'AEB'
    node.odom_v = 0.0
    out = None
    for k in range(0, 40):
        node.odom_rx = 1.0 + 0.025 * k
        out = run(node, now, messages, (0.67, -0.36), (1.0, 0.0), 1.0 + 0.025 * k,
                  lane_conf=0.1, gap_conf=0.5)
        node.safety_state = 'AEB'
        if out.drive.speed < 0:
            break
    assert out.drive.speed == -0.45 and out.drive.steering_angle == 0.30
    assert node.recovery.state == 'reverse'
