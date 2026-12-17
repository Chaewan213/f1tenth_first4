"""Choose LANE or GAP and forward the selected controller message to Safety Filter.

c2_tune: GAP->LANE 인계 보호(handoff.py)와 막힘 후진 복구(recovery.py) 추가.
C2_HANDOFF_GUARD=0, C2_REVERSE=0 이면 원본과 같은 동작."""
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
from handoff import HandoffGuard, HandoffSettings
from recovery import ReverseRecovery, ReverseSettings
from mode_selection import ModeSelection
from relay_core import CommandInput, Plan, fresh
from vehicle_graph import drive_graph_issue

LANE_INPUT = '/c2_transition/camera_cmd'
GAP_INPUT = '/c2_transition/lidar_cmd'
SELECTED = '/c2_transition/selected_cmd'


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
        self.safety_state, self.safety_rx = None, None
        self.filtered_speed, self.pending_gap = None, None
        self.stopping = False
        self.publisher = self.create_publisher(AckermannDriveStamped, SELECTED, 10)
        self.status_pub = self.create_publisher(String, '/c2_transition/status', 10)
        self.mode_pub = self.create_publisher(String, '/c2_transition/mode', 10)
        for mode, topic in (('LANE', LANE_INPUT), ('GAP', GAP_INPUT)):
            self.create_subscription(AckermannDriveStamped, topic,
                                     self.command_callback(mode), qos_profile_sensor_data)
        if self.selection.requested == 'AUTO':
            for mode, topic in (('LANE', '/plan/lane'), ('GAP', '/plan/gap')):
                self.create_subscription(LocalPlan, topic, self.plan_callback(mode), 10)
        self.create_subscription(AckermannDriveStamped, '/c2_transition/filtered_cmd',
                                 self.on_filtered, 10)
        self.create_subscription(String, '/c2_transition/safety_status', self.on_safety, 10)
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
        handoff = HandoffSettings.from_env()
        self.guard = HandoffGuard(handoff) if handoff is not None else None
        self.get_logger().info(f'GAP->LANE handoff guard: {handoff if handoff else "off"}')
        reverse = ReverseSettings.from_env()
        self.recovery = ReverseRecovery(reverse) if reverse is not None else None
        self.odom_v, self.odom_rx = None, None
        if self.recovery is not None:
            from nav_msgs.msg import Odometry
            self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.get_logger().info(f'stuck reverse recovery: {reverse if reverse else "off"}')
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

    def would_enter_lane(self, now):
        """ModeSelection 의 GAP->LANE 조건 중 제어기 준비 여부를 뺀 것 (인계 보호 대기 판단용)."""
        lane, gap, sel = self.plans['LANE'], self.plans['GAP'], self.selection
        return (self.gap_first
                and lane is not None and lane.valid and fresh(now, lane.received, sel.timeout)
                and lane.confidence >= sel.lane_high
                and gap is not None and gap.valid and fresh(now, gap.received, sel.timeout)
                and gap.confidence == 0.0)

    def on_odom(self, message):
        self.odom_v, self.odom_rx = message.twist.twist.linear.x, time.monotonic()

    def on_joy(self, message):
        self.deadman.update(time.monotonic(), message.buttons)

    def on_safety(self, message):
        self.safety_state, self.safety_rx = message.data, time.monotonic()

    def on_filtered(self, message):
        self.filtered_speed = message.drive.speed
        if message.drive.speed > 0 and fresh(time.monotonic(), self.pending_gap, self.command_timeout):
            self.gap_first = True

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
        if not fresh(now, self.safety_rx, self.command_timeout):
            return 'safety_feedback_missing_or_stale'
        if self.safety_state != 'OK':
            return 'safety_' + self.safety_state
        return None

    def tick(self):
        now = time.monotonic()
        commands = {mode: source.get(now, self.command_timeout) for mode, source in self.commands.items()}
        lane, gap = commands['LANE'], commands['GAP']
        reason = self.stop_reason(now)
        base_reason = reason
        permitted = reason is None
        lane_ok = permitted and lane is not None and lane.drive.speed > 0
        guard = getattr(self, 'guard', None)
        if guard is not None and lane_ok:
            lane_ok = guard.lane_entry_allowed(
                now, self.selection.mode, self.would_enter_lane(now),
                gap.drive.steering_angle if gap is not None else None,
                lane.drive.steering_angle)
        mode = self.selection.select(now, self.plans['LANE'], self.plans['GAP'],
                                     lane_ok,
                                     permitted and gap is not None and gap.drive.speed > 0,
                                     self.gap_first)
        message = commands[mode]
        if reason is None and message is None:
            reason = 'selected_command_missing_stale_or_invalid'
        previous_active = self.last_active
        if reason:
            selected = 'STOP'
            message = AckermannDriveStamped()
            message.header.stamp = self.get_clock().now().to_msg()
            message.header.frame_id = 'base_link'
        else:
            selected = mode
            reason = 'forwarded_original_command'
            if self.last_active == 'LANE' and mode == 'GAP':
                self.lane_to_gap += 1
            elif self.last_active == 'GAP' and mode == 'LANE':
                self.gap_to_lane += 1
            self.last_active = mode
        recovery = getattr(self, 'recovery', None)
        if recovery is not None:
            chosen = commands[mode]
            pushing = (base_reason == 'safety_AEB'
                       or (base_reason is None and chosen is not None and chosen.drive.speed > 0.2)
                       or (base_reason is None and mode == 'GAP' and gap is not None
                           and gap.drive.speed == 0.0))
            odom_v = self.odom_v if fresh(now, self.odom_rx, 0.3) else None
            override = recovery.update(now, base_reason in (None, 'safety_AEB'), odom_v, pushing,
                                       gap.drive.steering_angle if gap is not None else None)
            if override is not None:
                message = AckermannDriveStamped()
                message.header.stamp = self.get_clock().now().to_msg()
                message.header.frame_id = 'base_link'
                message.drive.speed, message.drive.steering_angle = override
                selected, reason = 'REVERSE', 'stuck_' + recovery.state
        if guard is not None:
            steer, speed, changed = guard.shape(now, selected, previous_active,
                                                message.drive.steering_angle, message.drive.speed)
            if changed:
                shaped = AckermannDriveStamped()
                shaped.header = message.header
                shaped.drive.speed, shaped.drive.steering_angle = speed, steer
                shaped.drive.acceleration = message.drive.acceleration
                shaped.drive.jerk = message.drive.jerk
                shaped.drive.steering_angle_velocity = message.drive.steering_angle_velocity
                message = shaped
        self.pending_gap = now if selected == 'GAP' and message.drive.speed > 0 else None
        self.publisher.publish(message)
        self.mode_pub.publish(String(data=mode))
        status = {
            'time': datetime.now().isoformat(timespec='milliseconds'), 'mode': mode,
            'selected': selected, 'reason': reason, 'speed': message.drive.speed,
            'steering': message.drive.steering_angle, 'safety_state': self.safety_state,
            'filtered_speed': self.filtered_speed, 'gap_start_complete': self.gap_first,
            'lane_to_gap': self.lane_to_gap, 'gap_to_lane': self.gap_to_lane,
            'lane_input_speed': lane.drive.speed if lane is not None else None,
            'lidar_input_speed': gap.drive.speed if gap is not None else None,
            'lane_confidence': self.plans['LANE'].confidence if self.plans['LANE'] else None,
            'gap_confidence': self.plans['GAP'].confidence if self.plans['GAP'] else None,
            'lane_input_steer': lane.drive.steering_angle if lane is not None else None,
            'lidar_input_steer': gap.drive.steering_angle if gap is not None else None,
            'handoff': guard.state if guard is not None else 'off',
            'recovery': recovery.state if recovery is not None else 'off',
            'odom_v': getattr(self, 'odom_v', None),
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
