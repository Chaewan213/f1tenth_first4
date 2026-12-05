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
SIDE_MARGIN = 0.00
SAFETY_MARGIN = 0.03

# Pure Pursuit
LOOKAHEAD = 0.45
ERPM_GAIN = 4614.0
CURVE_ERPM = 4500.0
STRAIGHT_ERPM = 5000.0
MAX_PATH_ERROR = 0.70

# Gap Follow
GAP_SPEED = 2500.0 / ERPM_GAIN
GAP_DISTANCE = 0.20
GAP_GAIN = 0.8

# Mode Switching
ENTER_DIST = 0.32
EXIT_DIST = 0.32
CLEAR_TIME = 0.0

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

        lx = c*delta[:,0] + s*delta[:,1]
        ly = -s*delta[:,0] + c*delta[:,1]

        distance = np.hypot(lx, ly)
        n = len(self.wp)

        tangent = np.roll(self.wp, -3, axis=0) - self.wp

        forward = (
            tangent[:,0]*c + tangent[:,1]*s
        ) > 0

        if self.index is None:
            candidates = np.arange(n)
        else:
            candidates = (
                self.index + np.arange(-8, 61)
            ) % n

        candidates = candidates[forward[candidates]]

        nearest = None

        if len(candidates):
            nearest = int(
                candidates[np.argmin(distance[candidates])]
            )

        if nearest is None or distance[nearest] > MAX_PATH_ERROR:

            candidates = np.flatnonzero(forward)

            if len(candidates) == 0:
                return None

            if self.index is not None:
                # Do not jump to an unrelated track section.
                step = (candidates-self.index) % n
                nearby = (step <= 100) | (step >= n-15)
                candidates = candidates[nearby]

            if len(candidates) == 0:
                return None

            nearest = int(
                candidates[np.argmin(distance[candidates])]
            )

            self.get_logger().info(
                f'WP RESELECT index={nearest} '
                f'error={distance[nearest]:.3f}',
                throttle_duration_sec=0.5
            )

        if distance[nearest] > MAX_PATH_ERROR:
            self.get_logger().warning(
                f'PATH ERROR={distance[nearest]:.3f}',
                throttle_duration_sec=0.5
            )
            return None

        self.index = nearest

        # Preview the upcoming curve.

        preview = 0.0
        length = 0.0

        for step in range(1, min(n, 80)):

            i = (nearest+step-1) % n
            j = (nearest+step) % n

            length += float(
                np.linalg.norm(self.wp[j]-self.wp[i])
            )

            if length > 0.90:
                break

            if length >= 0.35 and lx[j] > 0.05:

                angle = math.atan2(
                    2*WHEELBASE*ly[j],
                    max(distance[j]**2, 0.001)
                )

                preview = max(preview, abs(angle))


        ids = (
            nearest + np.arange(min(n, 100))
        ) % n

        route = self.wp[ids]

        arc = np.concatenate((
            [0.0],
            np.cumsum(np.linalg.norm(
                np.diff(route, axis=0),
                axis=1
            ))
        ))

        ff = 0.0

        if arc[-1] >= 0.45:

            px = np.interp(
                [0.05, 0.25, 0.45],
                arc, route[:,0]
            )

            py = np.interp(
                [0.05, 0.25, 0.45],
                arc, route[:,1]
            )

            p0 = np.array([px[0], py[0]])
            p1 = np.array([px[1], py[1]])
            p2 = np.array([px[2], py[2]])

            va = p1-p0
            vb = p2-p1
            vc = p2-p0

            cross = (
                va[0]*vb[1]
                - va[1]*vb[0]
            )

            denominator = (
                np.linalg.norm(va)
                * np.linalg.norm(vb)
                * np.linalg.norm(vc)
            )

            if denominator > 1e-6:

                curvature = (
                    2.0*cross/denominator
                )

                ff = math.atan(
                    WHEELBASE*curvature
                )

                ff = float(np.clip(
                    ff, -MAX_STEER, MAX_STEER
                ))

        preview = max(preview, abs(ff))

        self._curve_preview = preview

        u = float(np.clip(
            (math.degrees(preview)-5.0)/15.0,
            0.0, 1.0
        ))

        lookahead = 0.45-0.20*u

        # Select a forward target along the path.

        for step in range(min(n, 80)):

            idx = (nearest+step) % n

            if lx[idx] > 0.05 and distance[idx] >= lookahead:

                if distance[idx] > 2*lookahead:
                    return None

                steer = math.atan(
                    2*WHEELBASE*ly[idx]
                    / max(distance[idx]**2, 0.001)
                )

                pp_raw = steer

                if (
                    abs(ff) > abs(pp_raw)
                    and (
                        pp_raw*ff > 0.0
                        or abs(pp_raw) < math.radians(2.0)
                    )
                ):

                    correction = 0.35*(ff-pp_raw)

                    correction = float(np.clip(
                        correction,
                        -math.radians(5.0),
                        math.radians(5.0)
                    ))

                    steer = pp_raw + correction

                steer = float(np.clip(
                    steer, -MAX_STEER, MAX_STEER
                ))

                self.get_logger().info(
                    f'V53 PP '
                    f'Ld={lookahead:.2f} '
                    f'raw={math.degrees(pp_raw):.1f} '
                    f'ff={math.degrees(ff):.1f} '
                    f'final={math.degrees(steer):.1f}',
                    throttle_duration_sec=0.5
                )

                return steer

        return None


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




    def recovery_clearance(self, points, steer, horizon):

        if len(points) == 0:
            return 0.50

        k = math.tan(steer)/WHEELBASE

        front = WHEELBASE + FRONT_OVERHANG
        rear = REAR_OVERHANG
        width = CAR_WIDTH/2

        result = 0.50

        for d in np.linspace(0.0, horizon, 10):

            h = k*d

            if abs(k) < 1e-6:
                px, py = d, 0.0
            else:
                px = math.sin(h)/k
                py = (1-math.cos(h))/k

            dx = points[:,0]-px
            dy = points[:,1]-py

            lx = math.cos(h)*dx + math.sin(h)*dy
            ly = -math.sin(h)*dx + math.cos(h)*dy

            ex = np.maximum(
                np.maximum(lx-front, -rear-lx), 0.0
            )

            ey = np.maximum(
                np.abs(ly)-width, 0.0
            )

            result = min(
                result,
                float(np.min(np.hypot(ex, ey)))
            )

        return result



    def local_target(self, points, pp, prefer_side):

        t0 = time.monotonic()

        x, y, yaw = self._planning_pose

        if self.index is None:
            return None

        # 1. Upcoming reference waypoints

        n = len(self.wp)

        indices = (
            self.index + np.arange(min(n, 120))
        ) % n

        delta = self.wp[indices] - np.array([x,y])

        c = math.cos(yaw)
        s = math.sin(yaw)

        route = np.column_stack((
            c*delta[:,0] + s*delta[:,1],
            -s*delta[:,0] + c*delta[:,1]
        ))

        lengths = np.concatenate((
            [0.0],
            np.cumsum(np.linalg.norm(
                np.diff(route, axis=0), axis=1
            ))
        ))

        route = route[lengths <= 1.60]

        if len(route) < 3:
            return None

        # Reference path heading

        tangent = np.gradient(route, axis=0)

        route_heading = np.arctan2(
            tangent[:,1], tangent[:,0]
        )

        # 2. Bicycle-model prediction

        def advance(steer, d):

            k = math.tan(steer)/WHEELBASE
            h = k*d

            if abs(k) < 1e-6:
                return d, 0.0, h

            return (
                math.sin(h)/k,
                (1.0-math.cos(h))/k,
                h
            )

        def route_error(px, py, h):

            dist = np.hypot(
                route[:,0]-px,
                route[:,1]-py
            )

            j = int(np.argmin(dist))

            e = float(dist[j])

            dh = h-route_heading[j]

            eh = abs(math.atan2(
                math.sin(dh), math.cos(dh)
            ))

            return e, eh


        def wall_clearance(pts, steer, distance):

            if len(pts) == 0:
                return 0.20

            front = WHEELBASE + 0.08
            rear = 0.10
            half_width = CAR_WIDTH / 2.0

            result = 0.20

            for ratio in (0.33, 0.66, 1.0):

                px, py, h = advance(
                    steer, distance*ratio
                )

                dx = pts[:,0]-px
                dy = pts[:,1]-py

                ch = math.cos(h)
                sh = math.sin(h)

                lx = ch*dx + sh*dy
                ly = -sh*dx + ch*dy

                ex = np.maximum(
                    np.maximum(
                        lx-front, -rear-lx
                    ),
                    0.0
                )

                ey = np.maximum(
                    np.abs(ly)-half_width,
                    0.0
                )

                clearance = float(
                    np.min(np.hypot(ex, ey))
                )

                result = min(result, clearance)

            return result

        # 3. First-stage steering search


        first = []

        angles = np.unique(np.append(
            np.linspace(
                -MAX_STEER, MAX_STEER, 21
            ),
            pp
        ))

        for steer1 in angles:

            for d1 in (0.45, 0.35, 0.25, 0.20):

                if not self.path_free(
                    points, steer1, d1
                ):
                    continue

                if not self.coverage(steer1, d1):
                    continue

                x1, y1, h1 = advance(steer1, d1)

                e1, eh1 = route_error(x1, y1, h1)

                clearance1 = wall_clearance(
                    points, steer1, d1
                )

                wall_penalty = 12.0*max(
                    0.0, 0.06-clearance1
                )

                recovery_bonus = 0.0

                if (
                    clearance1 >= 0.01
                    and steer1*pp > 0.0
                ):
                    recovery_bonus = (
                        0.40*abs(steer1)/MAX_STEER
                    )

                direction_penalty = 0.0

                if (
                    self._gap_target is not None
                    and steer1*self._gap_target < 0.0
                ):
                    direction_penalty = 0.10

                score1 = (
                    0.5*d1
                    - 5.0*e1
                    - 2.0*eh1
                    - 0.15*abs(steer1-pp)
                    - wall_penalty
                    - direction_penalty
                    + recovery_bonus
                )

                first.append((
                    score1,
                    float(steer1),
                    d1,
                    x1, y1, h1
                ))

                break

        if not first:

            self.get_logger().warning(
                'V52 NO FIRST PATH',
                throttle_duration_sec=0.5
            )

            return None

        # 4. Preserve both avoidance directions
        #    in the second-stage search

        selected = []

        for side in (-1, 0, 1):

            group = [
                f for f in first
                if int(np.sign(f[1])) == side
            ]

            group.sort(
                key=lambda f: f[0],
                reverse=True
            )

            selected.extend(group[:2])

        selected.sort(
            key=lambda f: f[0],
            reverse=True
        )

        # 5. Search recovery steering combinations

        options = []

        second_angles = np.unique(np.append(
            np.linspace(
                -MAX_STEER, MAX_STEER, 5
            ),
            pp
        ))

        second_angles = sorted(
            second_angles,
            key=lambda s: abs(s-pp)
        )

        search_start = time.monotonic()

        for steer2 in second_angles:

            for f in selected:

                if time.monotonic()-search_start > 0.05:
                    break

                score1, steer1, d1, x1, y1, h1 = f

                c1 = math.cos(h1)
                s1 = math.sin(h1)

                # Transform current LiDAR points
                # into the predicted vehicle frame

                dx = points[:,0]-x1
                dy = points[:,1]-y1

                future_points = np.column_stack((
                    c1*dx + s1*dy,
                    -s1*dx + c1*dy
                ))

                for d2 in (0.75, 0.55, 0.35):

                    if not self.path_free(
                        future_points, steer2, d2
                    ):
                        continue

                    x2, y2, h2 = advance(
                        steer2, d2
                    )

                    xf = x1+c1*x2-s1*y2
                    yf = y1+s1*x2+c1*y2
                    hf = h1+h2

                    ef, ehf = route_error(
                        xf, yf, hf
                    )

                    # Intermediate deviation

                    xm, ym, hm = advance(
                        steer2, d2*0.5
                    )

                    xmid = x1+c1*xm-s1*ym
                    ymid = y1+s1*xm+c1*ym

                    emid, _ = route_error(
                        xmid, ymid, h1+hm
                    )

                    clearance2 = wall_clearance(
                        future_points, steer2, d2
                    )

                    wall_penalty2 = 16.0*max(
                        0.0, 0.06-clearance2
                    )

                    recovery_bonus2 = 0.0

                    if clearance2 >= 0.01:

                        _, eh_start = route_error(
                            x1, y1, h1
                        )

                        if ehf < eh_start:

                            recovery_bonus2 = (
                                0.50*abs(steer2)
                                / MAX_STEER
                            )

                    score = (
                        score1
                        + 0.6*d2
                        - 7.0*ef
                        - 4.0*emid
                        - 3.0*ehf
                        - 0.10*abs(steer2-steer1)
                        - wall_penalty2
                        + recovery_bonus2
                    )

                    options.append((
                        score,
                        steer1,
                        float(steer2),
                        d1,
                        d2,
                        ef,
                        ehf,
                        clearance2
                    ))

            if time.monotonic()-search_start > 0.05:
                break

        # 6. Select the best two-stage trajectory

        if options:

            best = max(
                options, key=lambda o: o[0]
            )

            steer = best[1]

            self.get_logger().info(
                f'V52 TWO-STAGE '
                f'pp={math.degrees(pp):.1f} '
                f's1={math.degrees(best[1]):.1f} '
                f's2={math.degrees(best[2]):.1f} '
                f'd1={best[3]:.2f} '
                f'd2={best[4]:.2f} '
                f'error={best[5]:.3f} '
                f'heading={math.degrees(best[6]):.1f} '
                f'clear={best[7]*100:.1f}cm '
                f'candidates={len(options)} '
                f'ms={(time.monotonic()-t0)*1000:.0f}',
                throttle_duration_sec=0.5
            )

        else:

            # Short safe first-stage fallback

            best = max(
                first, key=lambda o: o[0]
            )

            steer = best[1]

            self.get_logger().warning(
                f'V52 SHORT PATH '
                f'steer={math.degrees(steer):.1f} '
                f'd={best[2]:.2f} '
                f'clear={wall_clearance(points, best[1], best[2])*100:.1f}cm '
                f'ms={(time.monotonic()-t0)*1000:.0f}',
                throttle_duration_sec=0.5
            )

        self._gap_target = steer
        self._side = int(np.sign(steer))

        return float(steer)


    def local_target_legacy(self, points, pp, prefer_side):

        x, y, yaw = self._planning_pose

        c = math.cos(yaw)
        s = math.sin(yaw)

        # Upcoming waypoints in vehicle coordinates.

        n = len(self.wp)
        idx = self.index

        if idx is None:
            return None

        indices = (
            idx + np.arange(min(n, 100))
        ) % n

        route = self.wp[indices]

        delta = route - np.array([x, y])

        route_x = c*delta[:,0] + s*delta[:,1]
        route_y = -s*delta[:,0] + c*delta[:,1]

        local_route = np.column_stack(
            (route_x, route_y)
        )

        arc_length = np.concatenate((
            [0.0],
            np.cumsum(np.linalg.norm(
                np.diff(local_route, axis=0),
                axis=1
            ))
        ))

        local_route = local_route[
            arc_length <= 1.40
        ]

        if len(local_route) < 3:
            return None

        # Detect upcoming curve direction.

        tangent = np.diff(local_route, axis=0)

        heading = np.unwrap(np.arctan2(
            tangent[:,1], tangent[:,0]
        ))

        curve = float(
            heading[-1] - heading[0]
        )

        turn_side = 0

        if abs(curve) > math.radians(8):
            turn_side = int(np.sign(curve))

        # Search LiDAR space over +/- 90 degrees.

        angles = np.radians(
            np.arange(-90.0, 91.0, 1.0)
        )

        free = np.ones(
            len(angles), dtype=bool
        )

        dx = points[:,0] - self.lidar_xy[0]
        dy = points[:,1] - self.lidar_xy[1]

        ranges = np.hypot(dx, dy)
        bearings = np.arctan2(dy, dx)

        radius = CAR_WIDTH/2 + SIDE_MARGIN

        for i in range(len(points)):

            if dx[i] <= 0.0 or ranges[i] > 1.20:
                continue

            spread = math.asin(
                min(
                    1.0,
                    radius/max(ranges[i], 0.001)
                )
            )

            free &= (
                np.abs(angles-bearings[i])
                > spread
            )

        # Evaluate ALL reachable steering candidates.

        options = []
        collision_fail = 0
        coverage_fail = 0

        for steer in np.linspace(
            -MAX_STEER, MAX_STEER, 41
        ):

            k = math.tan(steer)/WHEELBASE

            for d in (0.55, 0.45, 0.35, 0.25, 0.20):

                if not self.path_free(
                    points, steer, d
                ):
                    collision_fail += 1
                    continue

                if not self.coverage(steer, d):
                    coverage_fail += 1
                    continue

                h = k*d

                if abs(k) < 1e-6:
                    xx, yy = d, 0.0
                else:
                    xx = math.sin(h)/k
                    yy = (1-math.cos(h))/k

                # Distance from predicted endpoint
                # to the upcoming waypoint path.

                errors = np.hypot(
                    local_route[:,0]-xx,
                    local_route[:,1]-yy
                )

                j = int(np.argmin(errors))

                path_error = float(errors[j])

                # Heading error at predicted endpoint.

                j2 = min(j+1, len(local_route)-1)
                j1 = max(j-1, 0)

                tx = (
                    local_route[j2,0]
                    - local_route[j1,0]
                )

                ty = (
                    local_route[j2,1]
                    - local_route[j1,1]
                )

                route_heading = math.atan2(ty, tx)

                heading_error = abs(math.atan2(
                    math.sin(h-route_heading),
                    math.cos(h-route_heading)
                ))

                # Inside-corner preference.

                inside_bonus = 0.0

                if turn_side and (
                    steer*turn_side > 0.0
                ):
                    inside_bonus = 0.30

                # Angular gap preference.
                # Collision and coverage remain mandatory.

                bearing = math.atan2(
                    yy-self.lidar_xy[1],
                    xx-self.lidar_xy[0]
                )

                q = int(np.argmin(
                    np.abs(angles-bearing)
                ))

                gap_bonus = 0.0

                if (
                    abs(bearing) <= math.pi/2
                    and free[q]
                ):
                    gap_bonus = 0.10

                # Prefer minimal deviation and recovery.

                score = (
                    0.5*d
                    - 8.0*path_error
                    - 2.5*heading_error
                    - 2.0*abs(steer-pp)
                    + inside_bonus
                    + gap_bonus
                )

                if self._gap_target is not None:
                    score -= 0.10*abs(
                        steer-self._gap_target
                    )

                if getattr(self, '_recovering', False):

                    if steer*pp > 0.0:

                        clearance = self.recovery_clearance(
                            points, steer, d
                        )

                        if clearance >= 0.01:

                            alignment = (
                                1.0
                                - abs(steer-pp)
                                / (2.0*MAX_STEER)
                            )

                            strength = (
                                abs(steer)/MAX_STEER
                            )

                            score += (
                                0.8*alignment
                                + 0.5*strength
                            )

                options.append((
                    score,
                    float(steer),
                    path_error,
                    heading_error,
                    inside_bonus,
                    xx,
                    yy
                ))

        if not options:

            self.get_logger().warning(
                f'NO TARGET collision={collision_fail} '
                f'coverage={coverage_fail}',
                throttle_duration_sec=0.5
            )

            return None

        best = max(
            options, key=lambda o: o[0]
        )

        self._gap_target = best[1]
        self._side = int(np.sign(best[1]))

        self.get_logger().info(
            f'AVOID pp={math.degrees(pp):.1f} '
            f'steer={math.degrees(best[1]):.1f} '
            f'path_error={best[2]:.3f} '
            f'heading_error={math.degrees(best[3]):.1f} '
            f'inside={int(best[4]>0)} '
            f'target=({best[5]:.2f},{best[6]:.2f}) '
            f'candidates={len(options)}',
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

            if self.grid is None:
                self.get_logger().warning(
                    'STOP: MAP unavailable',
                    throttle_duration_sec=1.0
                )
                self.stop()
                return

            pose = self.get_pose()

            if pose is None:
                self.get_logger().warning(
                    'STOP: POSE unavailable',
                    throttle_duration_sec=1.0
                )
                self.stop()
                return

            points = self.scan_points(msg)

            if points is None or len(points) == 0:
                self.get_logger().warning(
                    'STOP: SCAN unavailable',
                    throttle_duration_sec=1.0
                )
                self.stop()
                return

            self._planning_pose = pose
            pp=self.pure_pursuit(pose)
            if pp is None:
                self.get_logger().warning('STOP: PP unavailable',throttle_duration_sec=1.0)
                self.stop(); return
            # Front returns for mode selection; all returns for swept collision.
            front=points[points[:,0]>=self.lidar_xy[0]]
            labels=self.classify(front,pose)
            novel=front[labels==2]

            # Only frontal obstacles trigger GAP.
            bearing = np.arctan2(
                novel[:,1],
                novel[:,0]-self.lidar_xy[0]
            )
            novel = novel[
                np.abs(bearing) <= math.radians(45.0)
            ]
            novel_clear=self.path_free(novel,pp,ENTER_DIST)
            pp_clear=self.path_free(points,pp,ENTER_DIST)

            self._recovering = (
                self.mode in ('GAP', 'CORRECT')
                and novel_clear
            )

            pp_observed = self.coverage(pp, ENTER_DIST)

            if pp_clear and pp_observed:

                target = pp

                if self.mode != 'PP':

                    if self.clear_since is None:
                        self.clear_since = start

                    elif start-self.clear_since >= CLEAR_TIME:
                        self.set_mode('PP')

                        self.get_logger().info(
                            'PP RESUME: path clear'
                        )

                self._side = 0
                self._gap_target = None

            else:

                self.clear_since = None

                if not novel_clear:
                    self.set_mode('GAP')
                else:
                    self.set_mode('CORRECT')

                target = self.local_target(
                    points, pp, self._side
                )

                if target is None:
                    self.stop()
                    return

            prev=getattr(self,'_last_steer',0.)
            dt=min(.1,max(0.,time.monotonic()-getattr(self,'_last_steer_time',start-.05)))
            rate=360 if pp_clear else 450
            delta=target-prev
            if abs(delta)<math.radians(0.1): delta=0.
            steer=float(np.clip(prev+np.clip(delta,-math.radians(rate)*dt,math.radians(rate)*dt),-MAX_STEER,MAX_STEER))
            # 0–5 deg: straight target; >=15 deg: curve target.
            straight=float(np.clip(self.get_parameter('straight_erpm').value,3000.,5000.))

            preview = getattr(self, '_curve_preview', 0.0)

            angle = max(
                abs(math.degrees(pp)),
                abs(math.degrees(steer)),
                math.degrees(preview)
            )

            u = float(np.clip(
                (angle-5.0)/10.0, 0.0, 1.0
            ))

            erpm = straight+(CURVE_ERPM-straight)*u

            if self.mode == 'GAP':
                erpm = min(erpm, 3500.0)
            elif self.mode == 'CORRECT':
                erpm = min(erpm, 4000.0)

            erpm = min(erpm, float(np.clip(
                self.get_parameter('max_erpm').value,
                0.0, 5000.0
            )))

            speed=erpm/ERPM_GAIN
            # Extra stopping distance at higher speed; assumptions must be validated.
            # 0.15 s response and 1.0 m/s^2 braking are provisional, not measurements.
            recent = getattr(self, '_last_nonzero_speed', 0.)
            if time.monotonic()-getattr(self,'_last_nonzero_time',0.)>1.0:
                recent=0.
            braking_speed=max(speed,recent)

            chosen = None

            for trial in sorted(
                set([erpm,
                     min(erpm, 4500.0),
                     min(erpm, 4000.0),
                     min(erpm, 3500.0),
                     min(erpm, 3000.0),
                     min(erpm, 2500.0),
                     min(erpm, 2000.0),
                     min(erpm, 1800.0),
                     min(erpm, 1500.0),
                     min(erpm, 1200.0)]),
                reverse=True
            ):

                trial_speed = trial/ERPM_GAIN
                v_check = max(trial_speed, recent)

                stop_dist = max(
                    STOP_DIST,
                    v_check*.15 + v_check*v_check/2. + .05
                )

                horizon = max(
                    0.0, stop_dist-SAFETY_MARGIN
                )

                if (
                    self.coverage(
                        steer, max(ENTER_DIST, horizon)
                    )
                    and self.path_free(
                        points, steer, horizon
                    )
                ):
                    chosen = trial
                    break

            if chosen is None:

                alternate = self.local_target(
                    points, pp, self._side
                )

                if alternate is not None:
                    self.get_logger().info(
                        f'RETRY steer={math.degrees(alternate):.1f}',
                        throttle_duration_sec=0.5
                    )

                    # Steer while stopped, then reassess.
                    self.publish(0.0, alternate)
                    return

                self.get_logger().warning(
                    'STOP: no safe braking path',
                    throttle_duration_sec=0.5
                )
                self.stop()
                return

            if chosen < erpm:

                self.get_logger().info(
                    f'SLOW target={erpm:.0f} '
                    f'actual_cmd={chosen:.0f} '
                    f'stop={stop_dist:.3f}',
                    throttle_duration_sec=0.5
                )

            erpm = chosen
            speed = erpm/ERPM_GAIN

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
