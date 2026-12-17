"""Observe the Jetson's existing vehicle stack without creating publishers."""

ACKERMANN = 'ackermann_msgs/msg/AckermannDriveStamped'
DRIVE = '/drive'
MUX = 'ackermann_mux'
COMMAND_ROUTER = '/c2_transition/c2_command_router'
VESC_CONVERTER = 'ackermann_to_vesc_node'
VESC_DRIVER = 'vesc_driver_node'


def qualified_names(endpoints):
    return [f'{endpoint.node_namespace.rstrip("/")}/{endpoint.node_name}' for endpoint in endpoints]


def has_unique_endpoint(endpoints, node_name):
    return qualified_names(endpoints).count('/' + node_name) == 1


def mux_output(node):
    candidates = []
    for topic, types in node.get_topic_names_and_types():
        if ACKERMANN not in types:
            continue
        pubs = node.get_publishers_info_by_topic(topic)
        subs = node.get_subscriptions_info_by_topic(topic)
        if qualified_names(pubs) == ['/' + MUX] and has_unique_endpoint(subs, VESC_CONVERTER):
            candidates.append(topic)
    if len(candidates) != 1:
        raise ValueError('Expected one Ackermann mux output connected to ackermann_to_vesc_node')
    return candidates[0]


def drive_graph_issue(node, active):
    publishers = qualified_names(node.get_publishers_info_by_topic(DRIVE))
    expected = [COMMAND_ROUTER] if active else []
    if publishers != expected:
        return 'unexpected_drive_publishers'
    if not has_unique_endpoint(node.get_subscriptions_info_by_topic(DRIVE), MUX):
        return 'missing_or_duplicate_mux'
    if qualified_names(node.get_publishers_info_by_topic('/joy')) != ['/joy']:
        return 'missing_or_duplicate_joystick'
    teleop_publishers = qualified_names(node.get_publishers_info_by_topic('/teleop'))
    if (set(teleop_publishers) != {'/joy_teleop'}
            or node.get_node_names_and_namespaces().count(('joy_teleop', '/')) != 1):
        return 'missing_or_duplicate_manual_input'
    if not has_unique_endpoint(node.get_subscriptions_info_by_topic('/teleop'), MUX):
        return 'missing_or_duplicate_mux_manual_input'
    if (qualified_names(node.get_publishers_info_by_topic('/commands/motor/speed'))
            != ['/' + VESC_CONVERTER]
            or not has_unique_endpoint(
                node.get_subscriptions_info_by_topic('/commands/motor/speed'), VESC_DRIVER)):
        return 'vesc_speed_path_unavailable'
    try:
        mux_output(node)
    except (ValueError, RuntimeError):
        return 'mux_output_disconnected'
    return None
