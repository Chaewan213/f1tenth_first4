import math
import inspect
import time
import numpy as np
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.clock import Clock, ClockType
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import LaserScan
from ackermann_msgs.msg import AckermannDriveStamped
from tf2_ros import Buffer, TransformListener


# =========================================
# 1. PARAMETERS
# =========================================

BASE_FRAME = 'base_link'
MAP_FRAME = 'map'
SCAN_TOPIC = '/scan'

WAYPOINT_FILE = (
    Path(__file__).parent / 'waypoints_safe.csv'
)

# Vehicle
WHEELBASE = 0.32
CAR_WIDTH = 0.29
REAR_X = 0.0
FRONT_OVERHANG = 0.08
REAR_OVERHANG = 0.10
MAX_STEER = math.radians(30.0)
SIDE_MARGIN = 0.05
SAFETY_MARGIN = 0.10

# Pure Pursuit
LOOKAHEAD = 0.45
PP_SPEED = 0.55
MAX_PATH_ERROR = 0.70

# Gap Follow
GAP_SPEED = 0.5
GAP_DISTANCE = 0.20
GAP_GAIN = 0.8

# Mode Switching
ENTER_DIST = 0.20
EXIT_DIST = 0.30
CLEAR_TIME = 1.0

# Safety
STOP_DIST = 0.15
SLOW_DIST = 0.30
SCAN_TIMEOUT = 0.30
TF_TIMEOUT = 0.60
MAX_RANGE = 5.0


def yaw_from_quat(q):
    return math.atan2(
        2 * (q.w*q.z + q.x*q.y),
        1 - 2 * (q.y*q.y + q.z*q.z)
    )


class SlamGapFollow(Node):

    def __init__(self):
        super().__init__('slam_gap_follow')
        self.declare_parameter('self_filter', False)

        # Default output is a test topic
        self.declare_parameter(
            'drive_topic', '/slam_gap_test_drive'
        )

        drive_topic = self.get_parameter(
            'drive_topic'
        ).value

        # Load optimized waypoints only
        candidate = WAYPOINT_FILE.with_name(
            'waypoints_candidate.csv'
        )

        if not WAYPOINT_FILE.exists():
            raise RuntimeError(
                'waypoints_safe.csv not found'
            )

        if (
            candidate.exists()
            and candidate.read_bytes()
            != WAYPOINT_FILE.read_bytes()
        ):
            raise RuntimeError(
                'Safe waypoint file may be outdated'
            )

        self.wp = np.loadtxt(
            WAYPOINT_FILE,
            delimiter=',',
            ndmin=2
        )

        if (
            len(self.wp) < 10
            or self.wp.shape[1] != 2
            or not np.all(np.isfinite(self.wp))
        ):
            raise RuntimeError('Invalid waypoints')

        segments = (
            np.roll(self.wp, -1, axis=0)
            - self.wp
        )

        if np.max(
            np.linalg.norm(segments, axis=1)
        ) > 0.15:
            raise RuntimeError(
                'Waypoint interval too large'
            )

        self.index = None
        self.mode = 'PP'
        self.clear_since = None
        self.last_scan = None

        self.buffer = Buffer()
        self.listener = TransformListener(
            self.buffer, self
        )

        self.pub = self.create_publisher(
            AckermannDriveStamped,
            drive_topic, 10
        )

        self.sub = self.create_subscription(
            LaserScan,
            SCAN_TOPIC,
            self.callback,
            qos_profile_sensor_data
        )

        self.watch_clock = Clock(
            clock_type=ClockType.STEADY_TIME
        )

        self.timer = self.create_timer(
            0.1,
            self.watchdog,
            clock=self.watch_clock
        )

        self.get_logger().info(
            f'Loaded {len(self.wp)} waypoints'
        )

        self.get_logger().info(
            f'Output topic: {drive_topic}'
        )


    # =====================================
    # 2. LOCALIZATION
    # =====================================

    def get_pose(self):

        tf = self.buffer.lookup_transform(
            MAP_FRAME, BASE_FRAME, Time()
        )

        now = self.get_clock().now().nanoseconds
        stamp = Time.from_msg(
            tf.header.stamp
        ).nanoseconds

        if abs(now - stamp) / 1e9 > TF_TIMEOUT:
            return None

        t = tf.transform.translation
        yaw = yaw_from_quat(
            tf.transform.rotation
        )

        return (
            t.x + REAR_X * math.cos(yaw),
            t.y + REAR_X * math.sin(yaw),
            yaw
        )


    # =====================================
    # 3. PURE PURSUIT
    # =====================================

    def pure_pursuit(self, pose):

        x, y, yaw = pose

        delta = self.wp - np.array([x, y])

        c = math.cos(yaw)
        s = math.sin(yaw)

        lx = c * delta[:, 0] + s * delta[:, 1]
        ly = -s * delta[:, 0] + c * delta[:, 1]

        distance = np.hypot(lx, ly)
        n = len(self.wp)

        if self.index is None:

            candidates = np.arange(n)

        else:

            candidates = (
                self.index + np.arange(-5, 41)
            ) % n

        # Select points in the correct direction
        tangent = (
            self.wp[(candidates + 3) % n]
            - self.wp[candidates]
        )

        forward = (
            tangent[:, 0] * c
            + tangent[:, 1] * s
        ) > 0

        candidates = candidates[forward]

        if len(candidates) == 0:
            self.get_logger().warning(f'PP FAIL: line={__import__("inspect").currentframe().f_lineno}', throttle_duration_sec=0.5)
            return None

        nearest = int(
            candidates[
                np.argmin(distance[candidates])
            ]
        )

        if distance[nearest] > MAX_PATH_ERROR:
            self.get_logger().warning(
                f'PATH ERROR={distance[nearest]:.3f} m '
                f'pose=({x:.3f},{y:.3f}) '
                f'yaw={math.degrees(yaw):.1f} '
                f'nearest={nearest} '
                f'wp={self.wp[nearest].tolist()}',
                throttle_duration_sec=0.5
            )
            self.get_logger().warning(f'PP FAIL: line={__import__("inspect").currentframe().f_lineno}', throttle_duration_sec=0.5)
            return None

        self.index = nearest

        for step in range(min(n, 40)):

            idx = (nearest + step) % n

            if (
                lx[idx] > 0.05
                and distance[idx] >= LOOKAHEAD
            ):

                if distance[idx] > 2 * LOOKAHEAD:
                    self.get_logger().warning(f'PP FAIL: line={__import__("inspect").currentframe().f_lineno}', throttle_duration_sec=0.5)
                    return None

                curvature = (
                    2 * ly[idx] / distance[idx]**2
                )

                steer = math.atan(
                    WHEELBASE * curvature
                )

                self.get_logger().info(
                    f'PP pose=({x:.2f},{y:.2f}) '
                    f'yaw={math.degrees(yaw):.1f} '
                    f'nearest={nearest} target_idx={idx} '
                    f'target_xy={self.wp[idx].round(3).tolist()} '
                    f'lx={lx[idx]:.3f} ly={ly[idx]:.3f} '
                    f'PP_steer={math.degrees(steer):.1f}',
                    throttle_duration_sec=0.2
                )

                return float(np.clip(
                    steer, -MAX_STEER, MAX_STEER
                ))

        self.get_logger().warning(f'PP FAIL: line={__import__("inspect").currentframe().f_lineno}', throttle_duration_sec=0.5)
        return None


    # =====================================
    # 4. LIDAR TRANSFORMATION
    # =====================================

    def scan_points(self, msg):

        raw = np.asarray(msg.ranges, dtype=float)

        angles = (
            msg.angle_min
            + np.arange(len(raw))
            * msg.angle_increment
        )

        tf = self.buffer.lookup_transform(
            BASE_FRAME,
            msg.header.frame_id,
            Time()
        )

        t = tf.transform.translation
        yaw = yaw_from_quat(
            tf.transform.rotation
        )

        angles += yaw

        angles = np.arctan2(
            np.sin(angles),
            np.cos(angles)
        )

        # Valid LiDAR measurements
        hit = (
            np.isfinite(raw)
            & (raw >= msg.range_min)
            & (raw <= msg.range_max)
            & (raw > 0)
        )

        # Check front observation quality
        for degree in [20, 70]:

            limit = math.radians(degree)
            sector = np.abs(angles) <= limit

            if np.count_nonzero(sector) < 10:
                return None

            valid_ratio = np.mean(hit[sector])

            observed = np.sort(
                angles[sector & hit]
            )

            gaps = np.diff(
                np.r_[-limit, observed, limit]
            )

            if (
                valid_ratio < (0.50)
                or np.max(gaps) > math.radians(6 if degree == 20 else 8)
            ):
                self.get_logger().warning(
                    f'LiDAR sector={degree} '
                    f'valid={valid_ratio*100:.1f}% '
                    f'max_gap={math.degrees(np.max(gaps)):.1f}deg '
                    f'gap_start={math.degrees(np.r_[-limit, observed, limit][np.argmax(gaps)]):.1f} '
                    f'gap_end={math.degrees(np.r_[-limit, observed, limit][np.argmax(gaps)+1]):.1f}',
                    throttle_duration_sec=2.0
                )
                return None

        mask = (
            hit
            & (raw <= MAX_RANGE)
            & (np.abs(angles) <= math.radians(90))
        )

        x = (
            raw[mask] * np.cos(angles[mask])
            + t.x - REAR_X
        )

        y = (
            raw[mask] * np.sin(angles[mask])
            + t.y
        )

        points = np.column_stack([x, y])

        # Confirmed vehicle self-detection regions
        if self.get_parameter('self_filter').value:

            bx = points[:, 0] + REAR_X
            by = points[:, 1]

            body_a = (
                (bx >= 0.130)
                & (bx <= 0.175)
                & (by >= -0.105)
                & (by <= -0.070)
            )

            body_b = (
                (bx >= 0.235)
                & (bx <= 0.260)
                & (by >= -0.055)
                & (by <= -0.025)
            )

            body_c = (
                (bx >= 0.235)
                & (bx <= 0.270)
                & (by >= -0.025)
                & (by <= 0.000)
            )

            points = points[
                ~(body_a | body_b | body_c |
                ((bx >= 0.200) & (bx <= 0.238) &
                 (by >= -0.055) & (by <= -0.030)) |
                ((bx >= 0.165) & (bx <= 0.200) &
                 (by >= 0.045) & (by <= 0.070)))
            ]

        return points


    # =====================================
    # 5. PREDICTED PATH COLLISION CHECK
    # =====================================

    def path_free(self, points, steer, horizon):

        k = math.tan(steer) / WHEELBASE

        half_width = CAR_WIDTH/2 + SIDE_MARGIN

        front = (
            WHEELBASE + FRONT_OVERHANG
            + SAFETY_MARGIN
        )

        rear = REAR_OVERHANG + SAFETY_MARGIN

        steps = max(
            2, math.ceil(horizon / 0.04) + 1
        )

        for d in np.linspace(0, horizon, steps):

            heading = k * d

            if abs(k) < 1e-6:

                px, py = d, 0.0

            else:

                px = math.sin(heading) / k

                py = (
                    1 - math.cos(heading)
                ) / k

            dx = points[:, 0] - px
            dy = points[:, 1] - py

            c = math.cos(heading)
            s = math.sin(heading)

            lx = c * dx + s * dy
            ly = -s * dx + c * dy

            collision = (
                (lx >= -rear)
                & (lx <= front)
                & (np.abs(ly) <= half_width)
            )

            if np.any(collision):
                return False

        return True


    # =====================================
    # 6. GAP FOLLOW
    # =====================================

    def gap_follow(self, points, pp_steer):

        candidates = np.linspace(
            -MAX_STEER, MAX_STEER, 41
        )

        free = np.array([
            self.path_free(points, steer, GAP_DISTANCE)
            for steer in candidates
        ])

        self.get_logger().warning(
            f'GAP free={np.count_nonzero(free)}/41, '
            f'angles={np.round(np.degrees(candidates[free]), 1).tolist()}, '
            f'current_clear={self.path_free(points, 0.0, 0.0)}',
            throttle_duration_sec=0.5
        )

        blocked = points[
            (points[:, 0] >= -0.20)
            & (points[:, 0] <= 0.50)
            & (np.abs(points[:, 1]) <= 0.195)
        ]

        if len(blocked) > 0:
            self.get_logger().warning(
                f'BLOCKED count={len(blocked)}, '
                f'XY={np.round(blocked, 3).tolist()}',
                throttle_duration_sec=0.5
            )

        edges = np.diff(
            np.r_[False, free, False].astype(int)
        )

        starts = np.where(edges == 1)[0]
        ends = np.where(edges == -1)[0] - 1

        best = None
        best_score = -float('inf')

        previous = getattr(self, '_gap_target', None)

        for lo, hi in zip(starts, ends):

            if hi - lo < 2:
                continue

            for i in range(lo + 1, hi):

                steer = float(candidates[i])

                clearance = GAP_DISTANCE

                for extra in [0.10, 0.20]:

                    if self.path_free(
                        points, steer,
                        GAP_DISTANCE + extra
                    ):
                        clearance = GAP_DISTANCE + extra
                    else:
                        break

                margin = min(i - lo, hi - i) / 20.0

                score = (
                    3.0 * clearance
                    + 0.25 * margin
                    - 0.35 * abs(steer - pp_steer)
                )

                if previous is not None:
                    score -= 0.20 * abs(
                        steer - previous
                    )

                if score > best_score:
                    best_score = score
                    best = steer

        return best


    def set_mode(self, mode):

        if mode != self.mode:

            self.get_logger().info(
                f'{self.mode} -> {mode}'
            )

            self.mode = mode
            self.clear_since = None


    # =====================================
    # 8. MAIN CONTROL
    # =====================================

    def callback(self, msg):

        start = time.monotonic()
        self.last_scan = start

        now = self.get_clock().now().nanoseconds

        stamp = Time.from_msg(
            msg.header.stamp
        ).nanoseconds

        if abs(now - stamp) / 1e9 > SCAN_TIMEOUT:
            self.stop()
            return

        try:

            pose = self.get_pose()
            points = self.scan_points(msg)

        except Exception:

            self.stop()
            return

        if pose is None or points is None:

            self.stop()
            return

        pp = self.pure_pursuit(pose)

        if pp is None:

            self.stop()
            return

        stop_horizon = max(
            0.0, STOP_DIST - SAFETY_MARGIN
        )

        slow_horizon = max(
            0.0, SLOW_DIST - SAFETY_MARGIN
        )

        pp_clear = self.path_free(
            points, pp, ENTER_DIST
        )

        if self.mode == 'PP':
            self._gap_target = None

            if not pp_clear:
                self.set_mode('GAP')

        elif self.mode == 'GAP':
            if self.path_free(points, pp, EXIT_DIST):
                if self.clear_since is None:
                    self.clear_since = start
                elif start - self.clear_since >= CLEAR_TIME:
                    self.set_mode('PP')
            else:
                self.clear_since = None

        if self.mode == 'PP':
            target = pp
            speed = PP_SPEED
            self._gap_target = None

        else:
            speed = GAP_SPEED

            if pp_clear:
                target = pp
                self._gap_target = None

            else:
                target = self.gap_follow(points, pp)

                if target is None:
                    self.stop()
                    return

                previous = getattr(
                    self, '_gap_target', None
                )

                if (
                    previous is not None
                    and abs(previous) > math.radians(1)
                    and previous * target < 0
                    and self.path_free(
                        points, previous, GAP_DISTANCE
                    )
                ):
                    target = previous

                self._gap_target = target

        previous = getattr(self, '_last_steer', 0.0)
        now = time.monotonic()

        dt = min(0.1, max(0.0, now - getattr(
            self, '_last_steer_time', now - 0.05
        )))

        delta = target - previous

        if abs(delta) < math.radians(1):
            delta = 0.0

        rate = (
            150 if self.mode == 'GAP'
            and not pp_clear else 120
        )

        max_delta = math.radians(rate) * dt

        steer = float(np.clip(
            previous + np.clip(
                delta, -max_delta, max_delta
            ),
            -MAX_STEER, MAX_STEER
        ))

        final_stop_horizon = (
            max(stop_horizon, GAP_DISTANCE)
            if self.mode == 'GAP'
            else stop_horizon
        )
        if not self.path_free(
            points, steer, final_stop_horizon
        ):
            self.get_logger().warning(
                'STOP: predicted collision',
                throttle_duration_sec=0.5
            )
            self.publish(0.0, steer)
            return

        speed *= max(
            0.8,
            1 - 0.2 * abs(steer) / 0.28
        )

        # Actual commanded path is obstructed
        if not self.path_free(
            points, steer, slow_horizon
        ):
            speed = min(speed, 0.39)

        # Avoid unnecessary double deceleration
        elif not self.path_free(
            points, pp, slow_horizon
        ):
            speed = min(speed, 0.40)

        if self.mode == 'GAP':
            self.get_logger().info(
                f'GAP target={math.degrees(target):.1f} '
                f'cmd={math.degrees(steer):.1f} '
                f'speed={speed:.3f}',
                throttle_duration_sec=1.0
            )

        if time.monotonic() - start > SCAN_TIMEOUT:
            self.stop()
            return

        self.publish(speed, steer)


    # =====================================
    # 9. DRIVE COMMAND
    # =====================================

    def publish(self, speed, steer):
        self._last_steer = float(steer)
        self._last_steer_time = time.monotonic()


        msg = AckermannDriveStamped()

        msg.header.stamp = (
            self.get_clock().now().to_msg()
        )

        msg.header.frame_id = BASE_FRAME

        msg.drive.speed = float(speed)
        msg.drive.steering_angle = float(steer)

        self.pub.publish(msg)


    def stop(self):
        caller = inspect.currentframe().f_back
        self.get_logger().warning(
            f'STOP: {caller.f_code.co_name}, line={caller.f_lineno}',
            throttle_duration_sec=0.5
        )

        self.clear_since = None
        self.publish(
            0.0,
            getattr(self, '_last_steer', 0.0)
        )


    def watchdog(self):

        if (
            self.last_scan is None
            or time.monotonic() - self.last_scan
            > SCAN_TIMEOUT
        ):
            self.stop()


def main():

    rclpy.init()
    node = None

    try:

        node = SlamGapFollow()
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:

        if node is not None:

            if rclpy.ok():
                node.stop()

            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
