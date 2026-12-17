from dataclasses import replace
from pathlib import Path

import pytest

from driving_policy import Deadman, read_driving_settings
from vehicle_graph import ACKERMANN, drive_graph_issue, mux_output


@pytest.fixture
def settings():
    return read_driving_settings(Path(__file__).with_name('driving_tuning.yaml'))


def buttons(*pressed):
    return [int(index in pressed) for index in range(6)]


def test_deadman_requires_release_and_repress_after_start_and_loss(settings):
    deadman = Deadman(settings)
    deadman.update(1.0, buttons(5))
    assert not deadman.allowed(1.01)
    deadman.update(1.05, buttons())
    deadman.update(1.1, buttons(5))
    assert deadman.allowed(1.12)
    assert not deadman.allowed(1.31)
    deadman.update(1.32, buttons(5))
    assert not deadman.allowed(1.33)
    deadman.update(1.34, buttons())
    deadman.update(1.35, buttons(5))
    assert deadman.allowed(1.36)


def test_manual_and_malformed_joy_block_autonomy(settings):
    deadman = Deadman(settings)
    deadman.update(1.0, buttons())
    deadman.update(1.01, buttons(4, 5))
    assert not deadman.allowed(1.02)
    deadman.update(1.03, buttons(5))
    assert deadman.allowed(1.04)
    deadman.update(1.05, [])
    assert not deadman.allowed(1.06)


@pytest.mark.parametrize('settings_update', [
    {'joy_timeout': float('nan')}, {'autonomous_button': 6},
])
def test_out_of_bounds_drive_settings_are_rejected(settings, settings_update):
    with pytest.raises(ValueError):
        replace(settings, **settings_update)


class FakeGraph:
    manual_nodes = [('joy_teleop', '/')]

    def get_node_names_and_namespaces(self):
        return self.manual_nodes

    def __init__(self):
        self.pubs = {
            '/drive': [], '/joy': ['joy'], '/teleop': ['joy_teleop'],
            '/ackermann_cmd': ['ackermann_mux'],
            '/commands/motor/speed': ['ackermann_to_vesc_node'],
        }
        self.subs = {
            '/drive': ['ackermann_mux'], '/teleop': ['ackermann_mux'],
            '/ackermann_cmd': ['ackermann_to_vesc_node'],
            '/commands/motor/speed': ['vesc_driver_node'],
        }

    def endpoints(self, names):
        from types import SimpleNamespace
        return [SimpleNamespace(node_name=name.rsplit('/', 1)[-1],
                                node_namespace=name.rpartition('/')[0] or '/') for name in names]

    def get_publishers_info_by_topic(self, name):
        return self.endpoints(self.pubs.get(name, []))

    def get_subscriptions_info_by_topic(self, name):
        return self.endpoints(self.subs.get(name, []))

    def get_topic_names_and_types(self):
        return [('/ackermann_cmd', [ACKERMANN])]


def test_graph_requires_only_the_expected_drive_publisher_and_resolves_mux_output():
    graph = FakeGraph()
    assert mux_output(graph) == '/ackermann_cmd'
    assert drive_graph_issue(graph, active=False) is None
    assert drive_graph_issue(graph, active=True) == 'unexpected_drive_publishers'
    graph.pubs['/drive'] = ['/c2_transition/c2_command_router']
    assert drive_graph_issue(graph, active=True) is None
    graph.pubs['/drive'].append('wall_gap_pp')
    assert drive_graph_issue(graph, active=True) == 'unexpected_drive_publishers'


def test_unwired_mux_output_blocks_driving():
    graph = FakeGraph()
    graph.subs['/ackermann_cmd'] = []
    assert drive_graph_issue(graph, active=False) == 'mux_output_disconnected'


def test_one_joy_teleop_node_can_publish_default_stop_and_manual_commands():
    graph = FakeGraph()
    graph.pubs['/teleop'] = ['joy_teleop', 'joy_teleop']
    assert drive_graph_issue(graph, active=False) is None
    graph.pubs['/drive'] = ['/c2_transition/c2_command_router']
    assert drive_graph_issue(graph, active=True) is None


@pytest.mark.parametrize('publishers, nodes', [
    ([], [('joy_teleop', '/')]),
    (['joy_teleop', 'other'], [('joy_teleop', '/'), ('other', '/')]),
    (['joy_teleop', 'joy_teleop'], [('joy_teleop', '/'), ('joy_teleop', '/')]),
])
def test_missing_or_multiple_teleop_nodes_still_block_driving(publishers, nodes):
    graph = FakeGraph()
    graph.pubs['/teleop'] = publishers
    graph.manual_nodes = nodes
    assert drive_graph_issue(graph, active=False) == 'missing_or_duplicate_manual_input'
