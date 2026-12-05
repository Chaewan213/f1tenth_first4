import math
import time
import numpy as np
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.clock import Clock, ClockType
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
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
MAX_STEER = math.radians(20.0)
SIDE_MARGIN = 0.01
SAFETY_MARGIN = 0.10

# Pure Pursuit
LOOKAHEAD = 0.45
ERPM_GAIN = 4614.0
CURVE_ERPM = 3000.0
STRAIGHT_ERPM = 5000.0
MAX_PATH_ERROR = 0.70

# Gap Follow
GAP_SPEED = 2200.0 / ERPM_GAIN
GAP_DISTANCE = 0.20
GAP_GAIN = 0.8

# Mode Switching
ENTER_DIST = 0.30
EXIT_DIST = 0.35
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
        self.declare_parameter('max_erpm', 2000.0)
        self.declare_parameter('straight_erpm', STRAIGHT_ERPM)
        self.declare_parameter('map_topic', '/map')
        self.grid = None
        self._side = 0
        self._gap_target = None
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.map_sub = self.create_subscription(
            OccupancyGrid, self.get_parameter('map_topic').value,
            self.map_callback, qos)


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
            return None

        nearest = int(
            candidates[
                np.argmin(distance[candidates])
            ]
        )

        if distance[nearest] > MAX_PATH_ERROR:
            self.get_logger().warning(f'PATH ERROR={distance[nearest]:.3f}',throttle_duration_sec=.5)
            return None

        self.index = nearest

        for step in range(min(n, 40)):

            idx = (nearest + step) % n

            if (
                lx[idx] > 0.05
                and distance[idx] >= LOOKAHEAD
            ):

                if distance[idx] > 2 * LOOKAHEAD:
                    return None

                curvature = (
                    2 * ly[idx] / distance[idx]**2
                )

                steer = math.atan(
                    WHEELBASE * curvature
                )

                return float(np.clip(
                    steer, -MAX_STEER, MAX_STEER
                ))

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

        self.scan_angles = angles
        self.scan_hit = hit
        self.lidar_xy = np.array([t.x - REAR_X, t.y])

        mask = hit & (raw <= MAX_RANGE)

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

    def map_callback(self, msg):
        if msg.header.frame_id.lstrip('/') != MAP_FRAME or msg.info.resolution <= 0:
            self.grid = None
            return
        a = np.asarray(msg.data, dtype=np.int16)
        if a.size != msg.info.width * msg.info.height:
            self.grid = None
            return
        self.grid = (a.reshape(msg.info.height, msg.info.width), msg.info)

    def classify(self, points, pose):
        # 0=unknown/uncertain, 1=known wall, 2=new return in mapped free space.
        grid, info = self.grid
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        mx = x + c*points[:,0] - s*points[:,1]
        my = y + s*points[:,0] + c*points[:,1]
        o = info.origin
        a = yaw_from_quat(o.orientation)
        dx, dy = mx-o.position.x, my-o.position.y
        ix = np.floor((math.cos(a)*dx+math.sin(a)*dy)/info.resolution).astype(int)
        iy = np.floor((-math.sin(a)*dx+math.cos(a)*dy)/info.resolution).astype(int)
        wall = np.zeros(len(points), dtype=bool)
        free = np.ones(len(points), dtype=bool)
        r = max(1, math.ceil(0.10/info.resolution))
        for j in range(-r,r+1):
            for i in range(-r,r+1):
                xx, yy = ix+i, iy+j
                ok = (xx>=0)&(xx<grid.shape[1])&(yy>=0)&(yy<grid.shape[0])
                v = np.full(len(points), -1, dtype=np.int16)
                v[ok] = grid[yy[ok],xx[ok]]
                wall |= v>=65
                free &= (v>=0)&(v<=25)
        return np.where(wall,1,np.where(free,2,0))

    def coverage(self, steer, horizon):
        # Inspect bearings to the forward face of the swept vehicle.
        # This is a directional coverage heuristic, not proof of free space.
        k = math.tan(steer)/WHEELBASE
        bearings = []
        front = WHEELBASE+FRONT_OVERHANG+SAFETY_MARGIN
        w = CAR_WIDTH/2+SIDE_MARGIN
        for d in np.linspace(0,horizon,7):
            h=k*d
            px,py=(d,0.) if abs(k)<1e-6 else (math.sin(h)/k,(1-math.cos(h))/k)
            for y in np.linspace(-w,w,5):
                xx=px+math.cos(h)*front-math.sin(h)*y-self.lidar_xy[0]
                yy=py+math.sin(h)*front+math.cos(h)*y-self.lidar_xy[1]
                bearings.append(math.atan2(yy,xx))
        lo=min(bearings)-math.radians(3)
        hi=max(bearings)+math.radians(3)
        if lo < -math.pi/2 or hi > math.pi/2:
            return False
        angles, hit = self.scan_angles, self.scan_hit
        sector=(angles>=lo)&(angles<=hi)
        if np.count_nonzero(sector)<10:
            return False
        observed=np.sort(angles[sector&hit])
        gaps=np.diff(np.r_[lo,observed,hi])
        ratio=float(np.mean(hit[sector]))
        gap=float(np.max(gaps))
        if ratio<0.50 or gap>math.radians(8):
            self.get_logger().warning(
                f'COVERAGE ratio={ratio:.2f} gap={math.degrees(gap):.1f} '
                f'window={math.degrees(lo):.1f}:{math.degrees(hi):.1f}',
                throttle_duration_sec=1.0)
            return False
        return True


    def path_clearance(self, points, steer, horizon):
        if len(points) == 0:
            return 0.30

        k = math.tan(steer) / WHEELBASE
        front = WHEELBASE + FRONT_OVERHANG + SAFETY_MARGIN
        rear = REAR_OVERHANG + SAFETY_MARGIN
        width = CAR_WIDTH / 2 + SIDE_MARGIN

        values = []

        for d in np.linspace(horizon * 0.4, horizon, 6):
            h = k * d

            if abs(k) < 1e-6:
                px, py = d, 0.0
            else:
                px = math.sin(h) / k
                py = (1 - math.cos(h)) / k

            dx = points[:, 0] - px
            dy = points[:, 1] - py

            lx = math.cos(h)*dx + math.sin(h)*dy
            ly = -math.sin(h)*dx + math.cos(h)*dy

            ex = np.maximum(
                np.maximum(lx-front, -rear-lx), 0.0
            )
            ey = np.maximum(np.abs(ly)-width, 0.0)

            clearance = np.min(np.hypot(ex, ey))
            values.append(min(float(clearance), 0.30))

        return float(np.mean(values))

    def local_target(self, points, pp, prefer_side):
        options = []

        for steer in np.linspace(-MAX_STEER, MAX_STEER, 41):
            k = math.tan(steer) / WHEELBASE

            for d in (0.55, 0.45, 0.35, 0.25, 0.20):

                if not self.path_free(points, steer, d):
                    continue

                if not self.coverage(steer, d):
                    continue

                if abs(k) < 1e-6:
                    xx, yy = d, 0.0
                else:
                    xx = math.sin(k*d)/k
                    yy = (1-math.cos(k*d))/k

                side = (
                    0 if abs(yy) < 0.015
                    else int(np.sign(yy))
                )

                clearance = self.path_clearance(
                    points, steer, d
                )

                score = (
                    2.0*d
                    + 8.0*clearance
                    - 0.25*abs(steer-pp)
                )

                if self._gap_target is not None:
                    score -= 0.20*abs(
                        steer-self._gap_target
                    )

                options.append(
                    (score, float(steer), side,
                     xx, yy, clearance)
                )

                break

        if not options:
            return None

        same = [
            o for o in options
            if prefer_side and o[2] == prefer_side
        ]

        best = max(same or options, key=lambda o: o[0])

        if best[2] != 0:
            self._side = best[2]

        self._gap_target = best[1]

        self.get_logger().info(
            f'LOCAL target=({best[3]:.2f},{best[4]:.2f}) '
            f'steer={math.degrees(best[1]):.1f} '
            f'clearance={best[5]:.3f} side={self._side}',
            throttle_duration_sec=0.5
        )

        return best[1]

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
        start=time.monotonic()
        self.last_scan=start
        now=self.get_clock().now().nanoseconds
        stamp=Time.from_msg(msg.header.stamp).nanoseconds
        if abs(now-stamp)/1e9>SCAN_TIMEOUT:
            self.stop(); return
        try:

            if getattr(self, '_pose_fault', False):
                self.get_logger().warning(
                    'STOP: pose jump latched; check localization',
                    throttle_duration_sec=1.0
                )
                self.stop()
                return

            if self.grid is None:
                self.get_logger().warning(
                    'STOP: map unavailable',
                    throttle_duration_sec=1.0
                )
                self.stop()
                return

            try:
                pose = self.get_pose()
            except Exception as exc:
                self.get_logger().warning(
                    f'STOP: pose TF error: {exc}',
                    throttle_duration_sec=1.0
                )
                self.stop()
                return

            if pose is None:
                self.get_logger().warning(
                    'STOP: pose timeout',
                    throttle_duration_sec=1.0
                )
                self.stop()
                return

            if not np.all(np.isfinite(pose)):
                self.stop()
                return

            previous = getattr(self, '_checked_pose', None)
            previous_time = getattr(
                self, '_checked_pose_time', start
            )

            if previous is not None:
                dt_pose = max(0.0, start-previous_time)

                jump = math.hypot(
                    pose[0]-previous[0],
                    pose[1]-previous[1]
                )

                yaw_jump = abs(math.atan2(
                    math.sin(pose[2]-previous[2]),
                    math.cos(pose[2]-previous[2])
                ))

                limit = 0.12 + 1.2*dt_pose

                if (
                    jump > limit
                    or yaw_jump > math.radians(20+90*dt_pose)
                ):
                    self._pose_fault = True
                    self.get_logger().warning(
                        f'STOP: POSE JUMP '
                        f'd={jump:.3f} '
                        f'limit={limit:.3f} '
                        f'yaw={math.degrees(yaw_jump):.1f}'
                    )
                    self.stop()
                    return

            self._checked_pose = pose
            self._checked_pose_time = start

            try:
                points = self.scan_points(msg)
            except Exception as exc:
                self.get_logger().warning(
                    f'STOP: scan TF error: {exc}',
                    throttle_duration_sec=1.0
                )
                self.stop()
                return

            if points is None or len(points) == 0:
                self.get_logger().warning(
                    'STOP: scan unavailable',
                    throttle_duration_sec=1.0
                )
                self.stop()
                return

            pp=self.pure_pursuit(pose)
            if pp is None:
                self.get_logger().warning('STOP: PP unavailable',throttle_duration_sec=1.0)
                self.stop(); return
            # Front returns for mode selection; all returns for swept collision.
            front=points[points[:,0]>=self.lidar_xy[0]]
            labels=self.classify(front,pose)
            novel=front[labels==2]
            novel_clear=self.path_free(novel,pp,ENTER_DIST)
            pp_clear=self.path_free(points,pp,ENTER_DIST)
            if not novel_clear:
                self.set_mode('GAP')
                self.clear_since=None
            elif not pp_clear and self.mode!='GAP':
                self.set_mode('CORRECT')
            elif self.mode!='PP':
                if self.path_free(points,pp,EXIT_DIST):
                    if self.clear_since is None:
                        self.clear_since=start
                    elif start-self.clear_since>=CLEAR_TIME:
                        self.set_mode('PP')
                else:
                    self.clear_since=None
            target=pp
            if not pp_clear:
                target=self.local_target(points,pp,self._side)
                if target is None:
                    self.get_logger().warning('STOP: no safe local target',throttle_duration_sec=1.0)
                    self.stop(); return
            elif self.mode == 'PP':
                self._side=0
                self._gap_target=None
            prev=getattr(self,'_last_steer',0.)
            dt=min(.1,max(0.,time.monotonic()-getattr(self,'_last_steer_time',start-.05)))
            rate=180 if pp_clear else 220
            delta=target-prev
            if abs(delta)<math.radians(1): delta=0.
            steer=float(np.clip(prev+np.clip(delta,-math.radians(rate)*dt,math.radians(rate)*dt),-MAX_STEER,MAX_STEER))
            # 0–5 deg: straight target; >=15 deg: curve target.
            straight=float(np.clip(self.get_parameter('straight_erpm').value,3000.,5000.))
            u=float(np.clip((max(abs(math.degrees(pp)),abs(math.degrees(steer)))-5.)/10.,0.,1.))
            erpm=straight+(CURVE_ERPM-straight)*u
            if self.mode == 'GAP':
                erpm = min(erpm, 2200.)
            elif self.mode == 'CORRECT':
                erpm = min(erpm, 2000.)
            if not self.path_free(points,steer,max(0.,SLOW_DIST-SAFETY_MARGIN)) or not self.path_free(points,pp,max(0.,SLOW_DIST-SAFETY_MARGIN)):
                erpm=min(erpm,1800.)
            erpm=min(erpm,float(np.clip(self.get_parameter('max_erpm').value,0.,5000.)))
            speed=erpm/ERPM_GAIN
            # Extra stopping distance at higher speed; assumptions must be validated.
            # 0.15 s response and 1.0 m/s^2 braking are provisional, not measurements.
            recent = getattr(self, '_last_nonzero_speed', 0.)
            if time.monotonic()-getattr(self,'_last_nonzero_time',0.)>1.0:
                recent=0.
            braking_speed=max(speed,recent)
            stop_dist=max(STOP_DIST, braking_speed*.15+braking_speed*braking_speed/2.+.05)
            horizon=max(0.,stop_dist-SAFETY_MARGIN)
            if not self.coverage(steer,max(ENTER_DIST,horizon)):
                self.get_logger().warning(
                    'STOP: lidar coverage',
                    throttle_duration_sec=0.5
                )
                self.publish(0.,steer)
                return

            if not self.path_free(points,steer,horizon):
                self.set_mode('GAP')
                alternate = self.local_target(
                    points, pp, self._side
                )

                if alternate is not None:
                    self._gap_target = alternate
                    self.get_logger().info(
                        f'RETRY GAP steer={math.degrees(alternate):.1f}',
                        throttle_duration_sec=0.5
                    )
                    self.publish(0., alternate)
                    return

                self.get_logger().warning(
                    f'STOP: swept collision horizon={horizon:.2f}',
                    throttle_duration_sec=0.5
                )
                self.publish(0.,steer)
                return
            if time.monotonic()-start>SCAN_TIMEOUT:
                self.stop(); return
            self.get_logger().info(f'{self.mode} pose=({pose[0]:.2f},{pose[1]:.2f}) '
                f'pp={math.degrees(pp):.1f} cmd={math.degrees(steer):.1f} '
                f'new={len(novel)} erpm={erpm:.0f} stop={stop_dist:.2f}',throttle_duration_sec=.5)
            self.publish(speed,steer)
        except Exception as exc:
            self.get_logger().warning(f'STOP: {exc}',throttle_duration_sec=1.0)
            self.stop()

    # =====================================
    # 9. DRIVE COMMAND
    # =====================================

    def publish(self, speed, steer):
        if speed>0:
            self._last_nonzero_speed=float(speed)
            self._last_nonzero_time=time.monotonic()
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

        self.clear_since = None
        self.publish(0.0, getattr(self, '_last_steer', 0.0))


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
