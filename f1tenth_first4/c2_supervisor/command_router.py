"""Route native GAP commands or Safety Filter approved camera commands to the mux."""
import csv
from datetime import datetime
import json
import math
from pathlib import Path
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from ackermann_msgs.msg import AckermannDriveStamped
from race_msgs.msg import LocalPlan
from sensor_msgs.msg import Joy
from std_msgs.msg import String

from driving_policy import Deadman, read_driving_settings
from mode_selection import ModeSelection
from relay_core import CommandInput, Plan, fresh
from vehicle_graph import drive_graph_issue

LANE_INPUT = '/c2_transition/camera_cmd'
GAP_INPUT = '/c2_transition/lidar_cmd'
SELECTED = '/c2_transition/selected_cmd'
LANE_FILTERED = '/c2_transition/lane_filtered_cmd'
SAFETY_STATUS = '/c2_transition/safety_status'


class CommandRouter(Node):
    def __init__(self):
        super().__init__('c2_command_router')
        self.driving = self.declare_parameter('driving', False).value
        self.declare_parameter('stop_requested', False)
        self.plan_timeout = self.declare_parameter('plan_timeout', 0.3).value
        self.command_timeout = self.declare_parameter('command_timeout', 0.2).value
        if not (0 < self.command_timeout <= 0.2 and 0 < self.plan_timeout <= 0.5):
            raise ValueError('Invalid C-2 command or perception timeout')
        self.selection = ModeSelection(
            self.declare_parameter('requested_mode', 'AUTO').value, self.plan_timeout,
            self.declare_parameter('lane_high', 0.55).value,
            self.declare_parameter('lane_low', 0.30).value,
            self.declare_parameter('confirm_frames', 5).value)
        self.commands = {'LANE': CommandInput(), 'GAP': CommandInput()}
        self.plans = {'LANE': None, 'GAP': None}
        self.plan_stamps = {}
        self.gap_first = False
        self.safety_topic = '/safety/status' if self.driving else SAFETY_STATUS
        self.safety_state, self.safety_rx = None, None
        self.lane_filtered = CommandInput()
        self.stopping = False
        self.publisher = self.create_publisher(AckermannDriveStamped, SELECTED, 10)
        self.vehicle = self.create_publisher(AckermannDriveStamped, '/c2_transition/vehicle_cmd', 10)
        self.status_pub = self.create_publisher(String, '/c2_transition/status', 10)
        self.mode_pub = self.create_publisher(String, '/c2_transition/mode', 10)
        for mode, topic in (('LANE', LANE_INPUT), ('GAP', GAP_INPUT)):
            self.create_subscription(AckermannDriveStamped, topic,
                                     self.command_callback(mode), qos_profile_sensor_data)
        if self.selection.requested == 'AUTO':
            for mode, topic in (('LANE', '/plan/lane'), ('GAP', '/plan/gap')):
                self.create_subscription(LocalPlan, topic, self.plan_callback(mode), 10)
        if self.selection.requested != 'GAP':
            self.create_subscription(AckermannDriveStamped, LANE_FILTERED, self.on_filtered, 10)
            self.create_subscription(String, self.safety_topic, self.on_safety, 10)
        if self.driving:
            settings = read_driving_settings(Path(__file__).with_name('driving_tuning.yaml'))
            self.deadman = Deadman(settings)
            self.create_subscription(Joy, '/joy', self.on_joy, qos_profile_sensor_data)
        directory = Path.home() / ('c2_transition_logs_' + datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
        directory.mkdir()
        self.log = (directory / 'transition.csv').open('w', newline='', encoding='utf-8')
        self.writer = None
        self.last_log = 0.0
        self.previous = None
        self.last_active = None
        self.lane_to_gap = self.gap_to_lane = 0
        self.timer = self.create_timer(0.025, self.tick)
        self.get_logger().info(f'CSV: {self.log.name}')

    def command_callback(self, mode):
        def receive(message):
            self.commands[mode].update(time.monotonic(), message)
        return receive

    def plan_callback(self, mode):
        def receive(message):
            stamp = (message.header.stamp.sec, message.header.stamp.nanosec)
            if stamp <= self.plan_stamps.get(mode, (0, 0)):
                return
            self.plan_stamps[mode] = stamp
            valid = (message.header.frame_id == 'base_link'
                     and bool(message.points)
                     and math.isfinite(message.speed_limit) and message.speed_limit >= 0
                     and 0 <= message.confidence <= 1
                     and all(math.isfinite(v) for p in message.points for v in (p.x, p.y, p.z)))
            self.plans[mode] = Plan(time.monotonic(), message.confidence, valid)
        return receive

    def on_joy(self, message):
        self.deadman.update(time.monotonic(), message.buttons)

    def on_safety(self, message):
        self.safety_state, self.safety_rx = message.data, time.monotonic()

    def on_filtered(self, message):
        self.lane_filtered.update(time.monotonic(), message)

    def lane_safety_issue(self, now, filtered):
        if self.count_publishers(LANE_FILTERED) != 1 or self.count_publishers(self.safety_topic) != 1:
            return 'camera_safety_publishers_unavailable'
        if not fresh(now, self.safety_rx, self.command_timeout) or filtered is None:
            return 'safety_feedback_missing_or_stale'
        if self.safety_state != 'OK':
            return 'safety_' + self.safety_state
        return None

    def stop_reason(self, now):
        self.stopping |= self.get_parameter('stop_requested').value
        if self.stopping:
            return 'stop_requested'
        if self.driving:
            issue = drive_graph_issue(self, active=True)
            if issue:
                return issue
            if not self.deadman.allowed(now):
                return 'autonomous_deadman_inactive'
        topics = (LANE_INPUT, GAP_INPUT, SELECTED)
        if self.selection.requested == 'AUTO':
            topics += ('/plan/lane', '/plan/gap')
        if any(self.count_publishers(topic) > 1 for topic in topics):
            return 'multiple_route_publishers'
        return None

    def tick(self):
        now = time.monotonic()
        commands = {mode: source.get(now, self.command_timeout) for mode, source in self.commands.items()}
        lane, gap = commands['LANE'], commands['GAP']
        reason = self.stop_reason(now)
        filtered = self.lane_filtered.get(now, self.command_timeout)
        lane_issue = None
        if self.selection.requested != 'GAP':
            lane_issue = self.lane_safety_issue(now, filtered)
        permitted = reason is None
        # Finish an active camera AEB intervention before handing off to GAP.
        braking = self.selection.mode == 'LANE' and lane_issue == 'safety_AEB'
        mode = self.selection.select(
            now, self.plans['LANE'], self.plans['GAP'],
            permitted and lane_issue is None and lane is not None and lane.drive.speed > 0
            and filtered.drive.speed > 0,
            permitted and not braking and gap is not None and gap.drive.speed > 0,
            self.gap_first)
        message = gap if mode == 'GAP' else filtered
        if reason is None:
            if mode == 'LANE' and lane_issue:
                reason = lane_issue
            elif message is None or (mode == 'LANE' and lane is None):
                reason = 'selected_command_missing_stale_or_invalid'
            elif mode == 'LANE' and lane.drive.speed == 0 and filtered.drive.speed > 0:
                reason = 'camera_requested_stop'
        if reason:
            selected = 'STOP'
            message = AckermannDriveStamped()
            message.header.stamp = self.get_clock().now().to_msg()
            message.header.frame_id = 'base_link'
        else:
            selected = mode
            reason = 'forwarded_v4_to_mux' if mode == 'GAP' else 'forwarded_camera_through_aeb'
            if self.last_active == 'LANE' and mode == 'GAP':
                self.lane_to_gap += 1
            elif self.last_active == 'GAP' and mode == 'LANE':
                self.gap_to_lane += 1
            self.last_active = mode
        self.gap_first |= selected == 'GAP' and message.drive.speed > 0
        self.publisher.publish(message)
        self.vehicle.publish(message)
        self.mode_pub.publish(String(data=mode))
        status = {
            'time': datetime.now().isoformat(timespec='milliseconds'), 'mode': mode,
            'selected': selected, 'reason': reason, 'speed': message.drive.speed,
            'steering': message.drive.steering_angle, 'safety_state': self.safety_state,
            'filtered_speed': filtered.drive.speed if mode == 'LANE' and filtered is not None else None,
            'gap_start_complete': self.gap_first,
            'lane_to_gap': self.lane_to_gap, 'gap_to_lane': self.gap_to_lane,
            'lane_input_speed': lane.drive.speed if lane is not None else None,
            'lidar_input_speed': gap.drive.speed if gap is not None else None,
            'lane_confidence': self.plans['LANE'].confidence if self.plans['LANE'] else None,
            'gap_confidence': self.plans['GAP'].confidence if self.plans['GAP'] else None,
        }
        status = {k: None if isinstance(v, float) and not math.isfinite(v) else v
                  for k, v in status.items()}
        self.status_pub.publish(String(data=json.dumps(status, allow_nan=False)))
        if self.writer is None:
            self.writer = csv.DictWriter(self.log, fieldnames=status.keys())
            self.writer.writeheader()
        self.writer.writerow(status)
        signature = mode, selected, reason
        if signature != self.previous or now - self.last_log >= 2.0:
            self.get_logger().info(f'mode={mode} selected={selected} reason={reason} '
                                   f'v={message.drive.speed:.2f} steer={message.drive.steering_angle:.3f}')
            self.log.flush()
            self.previous, self.last_log = signature, now


def main():
    rclpy.init()
    node = None
    try:
        node = CommandRouter()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.log.close()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
