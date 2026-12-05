
import math
import time
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import LaserScan
from ackermann_msgs.msg import AckermannDriveStamped


class HybridFollow(Node):

    def __init__(self):
        super().__init__('hybrid_follow')

        # ======================================
        # 1. PARAMETERS
        # ======================================

        # 차량 제원
        self.wheelbase = 0.32
        self.car_width = 0.29
        self.max_steer = 0.28
        self.safety_margin = 0.07

        # LiDAR
        self.lidar_yaw = 0.0
        self.max_range = 4.0
        self.scan_timeout = 0.3

        # Wall Follow
        self.wall_side = -1       # -1: 오른쪽, 1: 왼쪽
        self.wall_dist = 0.55
        self.lookahead = 0.45

        self.kp = 1.0
        self.kd = 0.05

        # Gap Follow
        self.gap_fov = math.radians(70)
        self.gap_clearance = 1.0
        self.gap_gain = 0.8
        self.min_gap_angle = math.radians(8)

        # Mode Switching
        self.enter_dist = 1.0
        self.exit_dist = 1.25
        self.clear_time = 0.5
        self.stop_dist = 0.35

        # Speed [m/s]
        self.wall_speed = 0.4
        self.gap_speed = 0.25

        # 내부 변수
        self.mode = 'WALL'
        self.prev_error = None
        self.prev_time = None
        self.clear_since = None
        self.last_scan = None

        # ROS2
        self.sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            qos_profile_sensor_data
        )

        self.pub = self.create_publisher(
            AckermannDriveStamped,
            '/drive',
            10
        )

        self.timer = self.create_timer(
            0.1, self.watchdog
        )

    # ==========================================
    # 2. LiDAR Preprocessing
    # ==========================================

    def preprocess(self, msg):

        raw = np.array(msg.ranges, dtype=float)

        angles = (
            msg.angle_min
            + np.arange(len(raw)) * msg.angle_increment
            + self.lidar_yaw
        )

        angles = np.arctan2(
            np.sin(angles), np.cos(angles)
        )

        # 실제 측정값과 측정 불가능한 값 구분
        hit = (
            np.isfinite(raw)
            & (raw >= msg.range_min)
            & (raw <= msg.range_max)
            & (raw > 0)
        )

        # +inf: 측정 범위 내 장애물이 없다고 가정
        valid = hit | np.isposinf(raw)

        range_limit = min(
            self.max_range, msg.range_max
        )

        ranges = np.where(
            np.isposinf(raw),
            range_limit,
            raw
        )

        ranges = np.where(
            valid,
            np.clip(ranges, 0, range_limit),
            0.0
        )

        order = np.argsort(angles)

        return (
            angles[order],
            ranges[order],
            valid[order],
            hit[order]
        )

    # ==========================================
    # 3. Obstacle Detection
    # ==========================================

    def obstacle_detected(
        self, angles, ranges, hit, distance
    ):

        x = ranges * np.cos(angles)
        y = ranges * np.sin(angles)

        half_width = (
            self.car_width / 2
            + self.safety_margin
        )

        obstacle = (
            hit
            & (x > 0)
            & (x < distance)
            & (np.abs(y) < half_width)
        )

        return bool(np.any(obstacle))

    # ==========================================
    # 4. Wall Follow
    # ==========================================

    def get_range(
        self, angles, ranges, hit, target
    ):

        mask = (
            (np.abs(angles - target)
             <= math.radians(3))
            & hit
            & (ranges < self.max_range)
        )

        if not np.any(mask):
            return None

        return float(np.median(ranges[mask]))

    def wall_follow(
        self, angles, ranges, hit, now
    ):

        theta = math.radians(45)

        a = self.get_range(
            angles, ranges, hit,
            self.wall_side * math.radians(45)
        )

        b = self.get_range(
            angles, ranges, hit,
            self.wall_side * math.radians(90)
        )

        if a is None or b is None:
            return None

        alpha = math.atan2(
            a * math.cos(theta) - b,
            a * math.sin(theta)
        )

        # 현재 벽과의 수직 거리
        current_dist = b * math.cos(alpha)

        # 전방에서 예상되는 벽과의 거리
        predicted_dist = (
            current_dist
            + self.lookahead * math.sin(alpha)
        )

        error = self.wall_dist - predicted_dist

        derivative = 0.0

        if self.prev_error is not None:
            dt = now - self.prev_time

            if 0.001 < dt < 0.3:
                derivative = (
                    error - self.prev_error
                ) / dt

        self.prev_error = error
        self.prev_time = now

        steering = -self.wall_side * (
            self.kp * error
            + self.kd * derivative
        )

        return steering

    # ==========================================
    # 5. Gap Follow
    # ==========================================

    def gap_follow(
        self, angles, ranges, valid, hit
    ):

        mask = np.abs(angles) <= self.gap_fov

        a = angles[mask]
        r = ranges[mask]
        v = valid[mask]

        if len(r) < 3:
            return None

        # 기본적으로 충분한 거리가 확보된 영역
        free = v & (r >= self.gap_clearance)

        radius = (
            self.car_width / 2
            + self.safety_margin
        )

        # 모든 근거리 장애물 주변에 안전 영역 생성
        obstacle_indices = np.where(
            hit
            & (ranges <
               self.gap_clearance + radius)
        )[0]

        for i in obstacle_indices:

            distance = ranges[i]

            if distance <= radius:
                bubble_angle = math.pi / 2
            else:
                bubble_angle = math.asin(
                    radius / distance
                )

            diff = np.arctan2(
                np.sin(a - angles[i]),
                np.cos(a - angles[i])
            )

            free[
                np.abs(diff) <= bubble_angle
            ] = False

        # 연속적으로 열린 갭 탐색
        edges = np.diff(
            np.r_[False, free, False].astype(int)
        )

        starts = np.where(edges == 1)[0]
        ends = np.where(edges == -1)[0] - 1

        best_target = None
        best_score = -float('inf')

        for start, end in zip(starts, ends):

            width = a[end] - a[start]

            if width < self.min_gap_angle:
                continue

            center = (
                a[start] + a[end]
            ) / 2

            # 넓은 갭을 우선하되
            # 지나치게 측면인 갭에는 불이익
            score = width - 0.2 * abs(center)

            if score > best_score:
                best_score = score
                best_target = center

        # 안전하게 통과할 갭이 없으면 정지
        if best_target is None:
            return None

        steering = self.gap_gain * best_target

        return steering

    # ==========================================
    # 6. Mode Switching
    # ==========================================

    def set_mode(self, new_mode):

        if self.mode != new_mode:

            self.get_logger().info(
                f'{self.mode} -> {new_mode}'
            )

            self.mode = new_mode

            # 전환 시 미분항 초기화
            self.prev_error = None
            self.prev_time = None
            self.clear_since = None

    # ==========================================
    # 7. Main Control
    # ==========================================

    def scan_callback(self, msg):

        now = time.monotonic()
        self.last_scan = now

        angles, ranges, valid, hit = \
            self.preprocess(msg)

        front = np.abs(angles) < math.radians(60)

        # LiDAR 데이터 이상 시 정지
        if (
            len(angles) < 3
            or not np.any(front)
            or np.min(angles) > -math.radians(55)
            or np.max(angles) < math.radians(55)
            or np.mean(valid[front]) < 0.8
        ):
            self.clear_since = None
            self.prev_error = None
            self.publish_drive(0.0, 0.0)
            return

        # 긴급 정지
        if self.obstacle_detected(
            angles, ranges, hit, self.stop_dist
        ):
            self.set_mode('GAP')
            self.clear_since = None
            self.publish_drive(0.0, 0.0)
            return

        # 전방 장애물 확인
        blocked = self.obstacle_detected(
            angles, ranges, hit,
            self.enter_dist
        )

        # 벽을 정상적으로 추종할 수 있는지 확인
        wall_steer = self.wall_follow(
            angles, ranges, hit, now
        )

        # WALL -> GAP: 즉시 전환
        if self.mode == 'WALL':

            if blocked or wall_steer is None:
                self.set_mode('GAP')

        # GAP -> WALL: 안전 확인 후 전환
        elif self.mode == 'GAP':

            clear = not self.obstacle_detected(
                angles, ranges, hit,
                self.exit_dist
            )

            if clear and wall_steer is not None:

                if self.clear_since is None:
                    self.clear_since = now

                elif (
                    now - self.clear_since
                    >= self.clear_time
                ):
                    self.set_mode('WALL')

            else:
                self.clear_since = None

        # 모드별 조향 및 속도 계산
        if self.mode == 'WALL':

            steering = wall_steer
            speed = self.wall_speed

        else:

            steering = self.gap_follow(
                angles, ranges, valid, hit
            )

            speed = self.gap_speed

        if steering is None:
            self.publish_drive(0.0, 0.0)
            return

        # 최대 조향각 제한
        steering = float(np.clip(
            steering,
            -self.max_steer,
            self.max_steer
        ))

        # 조향각이 클수록 추가 감속
        speed *= (
            1.0
            - 0.5 * abs(steering)
            / self.max_steer
        )

        self.publish_drive(speed, steering)

    # ==========================================
    # 8. Drive Command
    # ==========================================

    def publish_drive(self, speed, steering):

        msg = AckermannDriveStamped()

        msg.header.stamp = (
            self.get_clock().now().to_msg()
        )

        msg.header.frame_id = 'base_link'

        msg.drive.speed = float(speed)
        msg.drive.steering_angle = float(steering)

        self.pub.publish(msg)

    # LiDAR 통신 중단 시 정지
    def watchdog(self):

        if (
            self.last_scan is None
            or time.monotonic() - self.last_scan
            > self.scan_timeout
        ):
            self.clear_since = None
            self.prev_error = None
            self.publish_drive(0.0, 0.0)


def main(args=None):

    rclpy.init(args=args)
    node = HybridFollow()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        node.publish_drive(0.0, 0.0)

    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
