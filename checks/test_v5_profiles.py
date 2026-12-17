"""Offline checks for the four submitted caps. Reuse the archive's ROS stubs."""
import math

import pytest

from relay_core import Plan
from switch3 import ModeSelection
from test_relay import Drive, router  # noqa: F401  (pytest fixture)


@pytest.fixture
def v5(router):
    node, clock, output = router
    node.selection = ModeSelection('AUTO', .3, .55, .30, 5)
    node.speed_profiles = {'LANE': (1.6, 1.0), 'GAP': (2.2, 1.35)}
    node.switch_speed = .70
    return node, clock, output


@pytest.mark.parametrize('mode,angles,expected', [
    ('LANE', [3.4, -3.6, 2.1, -1.9], [1.6, 1.0, 1.0, 1.6]),
    ('GAP', [5.9, -6.1, 4.1, -3.9], [2.2, 1.35, 1.35, 2.2]),
])
def test_curve_entry_and_release(v5, mode, angles, expected):
    node, clock, output = v5
    node.selection.mode = mode
    for stamp, (angle, limit) in enumerate(zip(angles, expected), 1):
        source = Drive(2.5, math.radians(angle), stamp)
        node.commands[mode].update(clock[0], source)
        if mode == 'LANE':
            node.on_filtered(source)
        node.tick()
        assert output[-1].drive.speed == pytest.approx(limit)
        assert output[-1].drive.steering_angle == source.drive.steering_angle
        assert source.drive.speed == 2.5
        clock[0] += .025


def test_transition_limit_and_release(v5):
    node, clock, output = v5
    # First forward GAP. Then provide three fresh pairs spanning 160 ms.
    for stamp, (t, mode, cap) in enumerate([
        (1.00, 'GAP', 2.2), (1.02, 'GAP', .70), (1.10, 'GAP', .70),
        (1.18, 'LANE', .70), (1.57, 'LANE', .70), (1.59, 'LANE', 1.6),
    ], 1):
        clock[0] = node.safety_rx = t
        lane = Drive(1.6, 0, stamp)
        node.commands['LANE'].update(t, lane)
        node.commands['GAP'].update(t, Drive(2.2, 0, stamp))
        node.on_filtered(lane)
        node.plans = {'LANE': Plan(t, .40, True), 'GAP': Plan(t, 0., True)}
        node.tick()
        assert node.selection.mode == mode
        assert output[-1].drive.speed == pytest.approx(cap)


def test_limit_does_not_raise_lower_input(v5):
    node, clock, output = v5
    node.commands['GAP'].update(clock[0], Drive(.42, .21))
    node.tick()
    assert output[-1].drive.speed == .42
