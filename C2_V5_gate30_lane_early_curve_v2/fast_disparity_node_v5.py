#!/usr/bin/env python3
"""
Fast Disparity Extender + Follow-the-Gap v5 (Swing-by + Lateral Edge Attenuation)
- Rear-axle referenced Tangent + Distance P-control Swing-by
- Front-clear conditional rear-wheel pass hold (safe on corners)
- Lateral extreme edge score attenuation (>55 deg) without angular continuity penalty
- Non-latching adaptive close-side scrape guard
- Sustained Max-Steer Boost (MSB: 4500 ERPM) + 8500/3100 ERPM speed profile
"""

import math
import time
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import LaserScan
from ackermann_msgs.msg import AckermannDriveStamped


class FastDisparityNodeV5(Node):
    def __init__(self):
        super().__init__('fast_disparity_node_v5')

        # --- Topics ---
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('drive_topic', '/drive')

        # --- Vehicle geometry (m) ---
        self.declare_parameter('half_width', 0.145)
        self.declare_parameter('front_half_width', 0.100)
        self.declare_parameter('lidar_to_front', 0.160)
        self.declare_parameter('lidar_to_rear', 0.413)
        self.declare_parameter('lidar_to_rear_axle', 0.260)
        self.declare_parameter('max_steer_rad', 0.36)

        # --- Speed & ERPM conversion ---
        self.declare_parameter('erpm_per_mps', 4614.0)
        self.declare_parameter('fast_erpm', 8500.0)
        self.declare_parameter('avoid_erpm', 3100.0)
        self.declare_parameter('max_steer_boost_erpm', 4500.0)
        self.declare_parameter('max_steer_boost_hold_sec', 0.25)
        self.declare_parameter('max_steer_boost_ratio', 0.88)
        self.declare_parameter('accel_limit_mps2', 6.5)
        self.declare_parameter('decel_limit_mps2', 16.0)

        # --- LiDAR & Disparity Extender ---
        self.declare_parameter('fov_deg', 105.0)
        self.declare_parameter('steer_fov_deg', 95.0)
        self.declare_parameter('edge_start_deg', 55.0)        # 측면 끝단 감점 시작 각도
        self.declare_parameter('edge_min_weight', 0.25)       # 시야 끝단(95도)에서의 최소 가중치
        self.declare_parameter('disparity_thresh', 0.16)
        self.declare_parameter('max_eval_range', 6.0)
        self.declare_parameter('min_valid_range', 0.06)
        self.declare_parameter('calib_frames', 20)

        # --- v5 Swing-by (Rear-Axle Tangent + Distance P-Control) ---
        self.declare_parameter('swing_target_dist', 0.22)     # 목표 측면 이격 거리 (m)
        self.declare_parameter('swing_engage_dist', 0.38)     # 스윙바이 진입 측면 거리 (m)
        self.declare_parameter('swing_kp_dist', 1.80)         # 거리 오차 게인
        self.declare_parameter('swing_k_tan', 0.75)           # 접선 각도 게인
        self.declare_parameter('swing_blend', 0.60)           # FTG와 스윙바이 혼합 비중 (0~1)

        # --- v5 Conditional Rear-Wheel Pass Hold (Straight/Open-Front Only) ---
        self.declare_parameter('rear_hold_dist', 0.22)        # 통과 후 완화 유지 이동거리 (m)
        self.declare_parameter('rear_hold_min_front', 1.20)   # 전방 최소 여유 거리 (커브 차단)
        self.declare_parameter('rear_hold_max_deg', 7.0)      # 홀드 중 허용 안쪽 조향각 (deg)

        # Load parameters
        self.scan_topic = self.get_parameter('scan_topic').value
        self.drive_topic = self.get_parameter('drive_topic').value

        self.half_width = float(self.get_parameter('half_width').value)
        self.front_half_w = float(self.get_parameter('front_half_width').value)
        self.lidar_to_front = float(self.get_parameter('lidar_to_front').value)
        self.lidar_to_rear = float(self.get_parameter('lidar_to_rear').value)
        self.lidar_to_rear_axle = float(self.get_parameter('lidar_to_rear_axle').value)
        self.max_steer_rad = float(self.get_parameter('max_steer_rad').value)

        self.erpm_per_mps = float(self.get_parameter('erpm_per_mps').value)
        self.fast_speed = float(self.get_parameter('fast_erpm').value) / self.erpm_per_mps
        self.avoid_speed = float(self.get_parameter('avoid_erpm').value) / self.erpm_per_mps
        self.msb_speed = float(self.get_parameter('max_steer_boost_erpm').value) / self.erpm_per_mps
        self.msb_hold_sec = float(self.get_parameter('max_steer_boost_hold_sec').value)
        self.msb_ratio = float(self.get_parameter('max_steer_boost_ratio').value)
        self.accel_limit = float(self.get_parameter('accel_limit_mps2').value)
        self.decel_limit = float(self.get_parameter('decel_limit_mps2').value)

        self.fov_rad = math.radians(float(self.get_parameter('fov_deg').value))
        self.steer_fov_rad = math.radians(float(self.get_parameter('steer_fov_deg').value))
        self.edge_start_rad = math.radians(float(self.get_parameter('edge_start_deg').value))
        self.edge_min_weight = float(self.get_parameter('edge_min_weight').value)
        self.disp_thresh = float(self.get_parameter('disparity_thresh').value)
        self.max_eval_range = float(self.get_parameter('max_eval_range').value)
        self.min_valid_range = float(self.get_parameter('min_valid_range').value)
        self.calib_frames_target = int(self.get_parameter('calib_frames').value)

        self.swing_target_dist = float(self.get_parameter('swing_target_dist').value)
        self.swing_engage_dist = float(self.get_parameter('swing_engage_dist').value)
        self.swing_kp_dist = float(self.get_parameter('swing_kp_dist').value)
        self.swing_k_tan = float(self.get_parameter('swing_k_tan').value)
        self.swing_blend = float(self.get_parameter('swing_blend').value)

        self.rear_hold_dist = float(self.get_parameter('rear_hold_dist').value)
        self.rear_hold_min_front = float(self.get_parameter('rear_hold_min_front').value)
        self.rear_hold_max_rad = math.radians(float(self.get_parameter('rear_hold_max_deg').value))

        # --- Runtime state ---
        self.calib_buf = []
        self.calib_done = False
        self.self_hit_mask = None

        self.prev_steer = 0.0
        self.curr_speed = self.avoid_speed
        self.state = 'AVOID'
        self.clear_t = 0.0
        self.obs_braking = False

        self.ms_hold_t = 0.0
        self.ms_sign = 0

        self.swing_side = 0       # +1: left obstacle, -1: right obstacle, 0: off
        self.hold_side = 0        # +1: left just passed, -1: right just passed
        self.hold_rem_dist = 0.0
        self.prev_close_l = False
        self.prev_close_r = False

        self.last_scan_t = None
        self.last_log_t = 0.0

        # --- ROS2 Pub / Sub ---
        scan_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5
        )
        self.sub_scan = self.create_subscription(LaserScan, self.scan_topic, self.scan_cb, scan_qos)
        self.pub_drive = self.create_publisher(AckermannDriveStamped, self.drive_topic, 10)

        self.get_logger().info(
            f'FastDisparityNodeV5 started | FAST={self.fast_speed * self.erpm_per_mps:.0f} '
            f'AVOID={self.avoid_speed * self.erpm_per_mps:.0f} MSB={self.msb_speed * self.erpm_per_mps:.0f} '
            f'| Edge>{math.degrees(self.edge_start_rad):.0f}d(min_w={self.edge_min_weight:.2f}) '
            f'| Swing d_tgt={self.swing_target_dist:.2f}m'
        )

    def publish_drive(self, speed: float, steer: float):
        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.drive.speed = float(speed)
        msg.drive.steering_angle = float(steer)
        self.pub_drive.publish(msg)

    def _preprocess_full_scan(self, msg: LaserScan):
        raw = np.asarray(msg.ranges, dtype=np.float64)
        n = raw.size
        if n < 10:
            return None, None, 0.01

        angles = msg.angle_min + np.arange(n, dtype=np.float64) * msg.angle_increment
        angles = (angles + math.pi) % (2.0 * math.pi) - math.pi

        if np.any(np.diff(angles) < 0.0):
            order = np.argsort(angles)
            angles = angles[order]
            raw = raw[order]

        ang_inc = float(np.median(np.diff(angles)))
        if ang_inc <= 1e-6:
            ang_inc = abs(float(msg.angle_increment)) if abs(msg.angle_increment) > 1e-6 else math.radians(0.5)

        r_max = min(float(msg.range_max) if np.isfinite(msg.range_max) and msg.range_max > 0.5 else 10.0, self.max_eval_range)
        r_min = max(float(msg.range_min) if np.isfinite(msg.range_min) and msg.range_min > 0.0 else 0.02, self.min_valid_range)

        invalid = (~np.isfinite(raw)) | (raw < r_min) | (raw <= 0.0)
        cleaned = np.where(invalid, r_max, np.clip(raw, r_min, r_max))

        if not self.calib_done:
            self.calib_buf.append(cleaned.copy())
            if len(self.calib_buf) >= self.calib_frames_target:
                stack = np.vstack(self.calib_buf)
                med = np.median(stack, axis=0)
                std = np.std(stack, axis=0)
                xs_c = med * np.cos(angles)
                ys_c = med * np.sin(angles)
                in_body = (
                    (xs_c >= -(self.lidar_to_rear + 0.02)) &
                    (xs_c <= (self.lidar_to_front + 0.02)) &
                    (np.abs(ys_c) <= (self.half_width + 0.02))
                )
                self.self_hit_mask = in_body & (med < 0.45) & (std < 0.03)
                self.calib_done = True
                self.calib_buf.clear()
                self.get_logger().info(
                    f'Calibration done: masked {int(np.sum(self.self_hit_mask))} static chassis rays.'
                )
            return None, None, ang_inc

        if self.self_hit_mask is not None and self.self_hit_mask.size == cleaned.size:
            cleaned = np.where(self.self_hit_mask, r_max, cleaned)

        if n >= 5:
            left_n = np.roll(cleaned, 1)
            right_n = np.roll(cleaned, -1)
            neighbor_min = np.minimum(left_n, right_n)
            spike_drop = (cleaned < neighbor_min - 0.35) & (np.abs(left_n - right_n) < 0.25)
            cleaned = np.where(spike_drop, 0.5 * (left_n + right_n), cleaned)

        return cleaned, angles, ang_inc

    def _apply_disparity_extender(self, r_clean: np.ndarray, angles: np.ndarray, ang_inc: float, tight: bool = False):
        r_clip = np.clip(r_clean, 0.0, self.max_eval_range)
        ext = r_clip.copy()
        n = ext.size

        jumps = np.where(np.abs(np.diff(r_clip)) > self.disp_thresh)[0]
        for idx in jumps:
            d1, d2 = float(r_clip[idx]), float(r_clip[idx + 1])
            closer = min(d1, d2)
            if closer <= 0.05:
                continue
            if tight:
                pad = int(math.ceil(math.atan2(self.half_width + 0.015, closer) / ang_inc))
            else:
                margin = min(0.065, 0.030 + 0.08 * closer)
                pad = int(math.ceil(math.atan2(self.half_width + margin, closer) / ang_inc)) + 1

            if d1 < d2:
                end = min(n, idx + 1 + pad)
                ext[idx + 1:end] = np.minimum(ext[idx + 1:end], closer)
            else:
                start = max(0, idx - pad)
                ext[start:idx + 1] = np.minimum(ext[start:idx + 1], closer)

        if not tight:
            max_b = max(2, int(math.ceil(math.radians(18.0) / ang_inc)))
            near_mask = (
                (r_clip > 0.05) &
                (r_clip < 0.38) &
                (np.abs(angles) >= math.radians(18.0)) &
                (np.abs(angles) <= math.radians(85.0))
            )
            for idx in np.where(near_mask)[0]:
                d = float(r_clip[idx])
                pad = min(max_b, int(math.ceil(math.atan2(self.half_width + 0.035, d) / ang_inc)))
                if angles[idx] > 0.0:
                    start = max(0, idx - pad)
                    ext[start:idx + 1] = np.minimum(ext[start:idx + 1], d)
                else:
                    end = min(n, idx + 1 + pad)
                    ext[idx:end] = np.minimum(ext[idx:end], d)

        return ext

    def scan_cb(self, msg: LaserScan):
        now = time.monotonic()
        if self.last_scan_t is None:
            dt = 0.05
        else:
            dt = float(np.clip(now - self.last_scan_t, 0.005, 0.15))
        self.last_scan_t = now

        r_full, angles_full, ang_inc = self._preprocess_full_scan(msg)
        if r_full is None:
            self.publish_drive(0.0, 0.0)
            return

        # --- 1. Full-scan Cartesian & Side Clearances ---
        xs_all = r_full * np.cos(angles_full)
        ys_all = r_full * np.sin(angles_full)

        along = (xs_all >= -(self.lidar_to_rear + 0.02)) & (xs_all <= (self.lidar_to_front - 0.01))
        l_pts = along & (ys_all > (self.half_width + 0.005))
        r_pts = along & (ys_all < -(self.half_width + 0.005))
        l_side = float(np.percentile(ys_all[l_pts] - self.half_width, 5)) if np.any(l_pts) else 1.5
        r_side = float(np.percentile((-ys_all[r_pts]) - self.half_width, 5)) if np.any(r_pts) else 1.5

        # --- 2. Rear-Axle Frame Polar Coordinates for Swing-by ---
        xr_all = xs_all + self.lidar_to_rear_axle
        yr_all = ys_all
        theta_rear = np.arctan2(yr_all, xr_all)
        dist_rear = np.hypot(xr_all, yr_all) - self.half_width

        sw_l_mask = (
            (theta_rear >= math.radians(45.0)) &
            (theta_rear <= math.radians(130.0)) &
            (dist_rear > 0.0) &
            (dist_rear < 0.65)
        )
        sw_r_mask = (
            (theta_rear <= -math.radians(45.0)) &
            (theta_rear >= -math.radians(130.0)) &
            (dist_rear > 0.0) &
            (dist_rear < 0.65)
        )

        if np.any(sw_l_mask):
            dl, tl = dist_rear[sw_l_mask], theta_rear[sw_l_mask]
            k = max(1, int(dl.size * 0.08))
            ik = np.argpartition(dl, k - 1)[:k]
            sw_l_dist = float(np.mean(dl[ik]))
            sw_l_ang = float(np.mean(tl[ik]))
        else:
            sw_l_dist, sw_l_ang = 1.5, math.pi / 2.0

        if np.any(sw_r_mask):
            dr, tr = dist_rear[sw_r_mask], theta_rear[sw_r_mask]
            k = max(1, int(dr.size * 0.08))
            ik = np.argpartition(dr, k - 1)[:k]
            sw_r_dist = float(np.mean(dr[ik]))
            sw_r_ang = float(np.mean(tr[ik]))
        else:
            sw_r_dist, sw_r_ang = 1.5, -math.pi / 2.0

        # --- 3. Forward FOV Disparity Extender & Corridor Distances ---
        fov_mask = np.abs(angles_full) <= self.fov_rad
        r_clean = r_full[fov_mask]
        angles = angles_full[fov_mask]
        xs_fov = r_clean * np.cos(angles)
        ys_fov = r_clean * np.sin(angles)

        ext = self._apply_disparity_extender(r_clean, angles, ang_inc, tight=False)

        f_hit = (
            (xs_fov >= self.lidar_to_front) &
            (np.abs(ys_fov) <= self.front_half_w) &
            (np.abs(angles) <= math.radians(25.0))
        )
        bumper = max(0.0, float(np.percentile(xs_fov[f_hit], 10)) - self.lidar_to_front) if np.any(f_hit) else 3.0

        in_rc = (xs_fov >= self.lidar_to_front) & (np.abs(ys_fov) <= (self.half_width + 0.02))
        raw_corr = max(0.0, float(np.percentile(xs_fov[in_rc], 5)) - self.lidar_to_front) if np.any(in_rc) else bumper

        xs_ext = ext * np.cos(angles)
        ys_ext = ext * np.sin(angles)
        in_c = (xs_ext >= self.lidar_to_front) & (np.abs(ys_ext) <= 0.155)
        ext_corr = max(0.0, float(np.min(xs_ext[in_c])) - self.lidar_to_front) if np.any(in_c) else bumper
        corr = min(bumper, max(ext_corr, raw_corr * 0.90))

        in_b = (xs_ext >= self.lidar_to_front) & (np.abs(ys_ext) <= 0.185) & (xs_ext <= 2.0)
        if np.any(in_b):
            eff = min(corr, max(max(0.0, float(np.min(xs_ext[in_b])) - self.lidar_to_front) + 0.20, raw_corr * 0.90))
        else:
            eff = corr

        ext_s = ext
        used_fb = False
        raw_max = float(np.max(np.minimum(r_clean, self.max_eval_range)))
        ext_max = float(np.max(ext))
        if ext_max < 0.95 and (raw_max - ext_max) > 0.30:
            et = self._apply_disparity_extender(r_clean, angles, ang_inc, tight=True)
            if float(np.max(et)) > ext_max + 0.12:
                ext_s = et
                used_fb = True

        # --- 4. Follow-the-Gap with Lateral Edge Attenuation ---
        fwd = np.abs(angles) <= self.steer_fov_rad
        ef, af = ext_s[fwd], angles[fwd]
        es = np.minimum(ef, 2.5)
        esc = np.minimum(ef, 3.5)
        rm, md, mind = float(np.max(ef)), float(np.max(es)), float(np.min(es))

        if md <= 0.45 or (md - mind) < 0.20:
            best_a = self.max_steer_rad if l_side >= r_side else -self.max_steer_rad
        else:
            gt = min(md * 0.85, 2.10) if (rm >= 3.0 and md >= 2.2) else min(md * 0.85, max(0.65, md * 0.68))
            padded = np.concatenate(([False], es >= gt, [False]))
            diff = np.diff(padded.astype(np.int8))
            starts = np.where(diff == 1)[0]
            ends = np.where(diff == -1)[0]

            cands = []
            min_w = max(2, int(math.radians(3.0) / ang_inc))
            edge_span = max(self.steer_fov_rad - self.edge_start_rad, math.radians(5.0))
            for s, e in zip(starts, ends):
                if (e - s) < min_w and starts.size > 1:
                    continue
                ss, sc, sa = es[s:e], esc[s:e], af[s:e]
                dp = np.concatenate(([False], ss >= float(np.max(ss)) * 0.90, [False]))
                dd = np.diff(dp.astype(np.int8))
                ds = np.where(dd == 1)[0]
                de = np.where(dd == -1)[0]
                if ds.size > 0:
                    widest = int(np.argmax(de - ds))
                    aim = float(sa[(ds[widest] + de[widest] - 1) // 2])
                else:
                    aim = float(sa[(e - s) // 2])

                base_score = ((e - s) * ang_inc) * (0.55 * float(np.mean(sc)) + 0.45 * float(np.percentile(sc, 85)))
                abs_aim = abs(aim)
                if abs_aim > self.edge_start_rad:
                    ratio = min(1.0, (abs_aim - self.edge_start_rad) / edge_span)
                    edge_w = 1.0 - (1.0 - self.edge_min_weight) * ratio
                else:
                    edge_w = 1.0
                score = base_score * edge_w
                cands.append((score, aim))

            if cands:
                cands.sort(key=lambda x: x[0], reverse=True)
                best_a = cands[0][1]
            else:
                best_a = float(af[int(np.argmax(es))])

        raw = float(np.clip(best_a, -self.max_steer_rad, self.max_steer_rad))

        if (eff < 1.50) or (corr < 1.50):
            self.obs_braking = True
        elif self.state == 'FAST' and corr >= 1.35 and abs(self.prev_steer) < math.radians(5.0):
            self.obs_braking = False

        front_clear = min(bumper, corr)

        # --- 5. Conditional Rear-Wheel Pass Distance Hold (Open Front Only) ---
        close_l = (l_side < 0.20)
        close_r = (r_side < 0.20)
        if self.prev_close_l and not close_l:
            self.hold_side = 1
            self.hold_rem_dist = self.rear_hold_dist
        elif self.prev_close_r and not close_r:
            self.hold_side = -1
            self.hold_rem_dist = self.rear_hold_dist
        self.prev_close_l, self.prev_close_r = close_l, close_r

        if self.hold_rem_dist > 0.0:
            self.hold_rem_dist = max(0.0, self.hold_rem_dist - self.curr_speed * dt)
            if self.hold_rem_dist <= 0.0:
                self.hold_side = 0

        # --- 6. Rear-Axle Swing-by (Tangent + Distance P-Control) ---
        if self.swing_side == 1:
            if (sw_l_dist > self.swing_engage_dist + 0.10) or (r_side < 0.14) or (raw < -math.radians(8.0)):
                self.swing_side = 0
            elif (abs(raw) < math.radians(8.0) and front_clear >= 1.40 and sw_l_ang > math.radians(95.0)):
                self.swing_side = 0
        elif self.swing_side == -1:
            if (sw_r_dist > self.swing_engage_dist + 0.10) or (l_side < 0.14) or (raw > math.radians(8.0)):
                self.swing_side = 0
            elif (abs(raw) < math.radians(8.0) and front_clear >= 1.40 and sw_r_ang < -math.radians(95.0)):
                self.swing_side = 0

        if self.swing_side == 0 and self.obs_braking:
            if (sw_l_dist < self.swing_engage_dist and sw_l_dist < sw_r_dist - 0.05 and
                    r_side > 0.18 and raw > math.radians(3.0)):
                self.swing_side = 1
            elif (sw_r_dist < self.swing_engage_dist and sw_r_dist < sw_l_dist - 0.05 and
                    l_side > 0.18 and raw < -math.radians(3.0)):
                self.swing_side = -1

        if self.swing_side != 0:
            w = self.swing_blend * float(np.clip((front_clear - 0.35) / 0.50, 0.0, 1.0))
            if self.swing_side == 1:
                tan_err = sw_l_ang - (math.pi / 2.0)
                dist_err = sw_l_dist - self.swing_target_dist
                if dist_err >= 0.0 and tan_err < 0.0:
                    tan_err = 0.0
                swing_steer = float(np.clip(
                    self.swing_k_tan * tan_err + self.swing_kp_dist * dist_err,
                    -self.max_steer_rad, self.max_steer_rad
                ))
                blended = (1.0 - w) * raw + w * swing_steer
                raw = max(raw, blended) if (front_clear < 0.75 and raw > 0.0) else blended
            else:
                tan_err = sw_r_ang + (math.pi / 2.0)
                dist_err = sw_r_dist - self.swing_target_dist
                if dist_err >= 0.0 and tan_err > 0.0:
                    tan_err = 0.0
                swing_steer = float(np.clip(
                    self.swing_k_tan * tan_err - self.swing_kp_dist * dist_err,
                    -self.max_steer_rad, self.max_steer_rad
                ))
                blended = (1.0 - w) * raw + w * swing_steer
                raw = min(raw, blended) if (front_clear < 0.75 and raw < 0.0) else blended
            raw = float(np.clip(raw, -self.max_steer_rad, self.max_steer_rad))

        hold_active = False
        if self.hold_side != 0 and front_clear >= self.rear_hold_min_front:
            if self.hold_side == 1 and raw > self.rear_hold_max_rad:
                raw = min(raw, self.rear_hold_max_rad)
                hold_active = True
            elif self.hold_side == -1 and raw < -self.rear_hold_max_rad:
                raw = max(raw, -self.rear_hold_max_rad)
                hold_active = True

        # --- 7. Non-Latching Adaptive Close-Side Scrape Guard ---
        side_unwinding = False
        if front_clear >= 0.38:
            u_start, u_zero = (0.085, 0.045) if front_clear >= 0.85 else (0.055, 0.025)
            span = max(u_start - u_zero, 0.01)
            if l_side < u_start and raw > 0.0:
                side_unwinding = True
                raw = 0.0 if l_side <= u_zero else min(raw, self.max_steer_rad * (((l_side - u_zero) / span) ** 1.5))
            elif r_side < u_start and raw < 0.0:
                side_unwinding = True
                raw = 0.0 if r_side <= u_zero else max(raw, -self.max_steer_rad * (((r_side - u_zero) / span) ** 1.5))

        # --- 8. Steering Smoothing ---
        same_dir = (raw * self.prev_steer) >= 0.0
        if same_dir and abs(raw) >= abs(self.prev_steer):
            alpha = 0.72
        elif (not same_dir) and abs(raw) > math.radians(2.5):
            alpha = 0.85 if corr < 1.0 else 0.80
        else:
            alpha = 0.95 if side_unwinding else 0.88
        self.prev_steer = float(np.clip(alpha * raw + (1.0 - alpha) * self.prev_steer,
                                        -self.max_steer_rad, self.max_steer_rad))

        # --- 9. Sustained Max-Steer Boost (MSB) ---
        is_ms = abs(self.prev_steer) >= (self.max_steer_rad * self.msb_ratio)
        cur_sign = 1 if self.prev_steer > 0.0 else (-1 if self.prev_steer < 0.0 else 0)
        if is_ms and cur_sign == self.ms_sign:
            self.ms_hold_t += dt
        elif is_ms:
            self.ms_sign = cur_sign
            self.ms_hold_t = dt
        else:
            self.ms_sign = 0
            self.ms_hold_t = 0.0
        ms_boost = is_ms and (self.ms_hold_t >= self.msb_hold_sec) and (bumper > 0.12)

        # --- 10. Speed State Machine ---
        abs_tgt = abs(math.degrees(best_a))
        abs_st = abs(math.degrees(self.prev_steer))
        safe = (corr >= 1.35) and (eff >= 1.25) and (abs_tgt <= 7.5) and (abs_st <= 6.5)
        self.clear_t = (self.clear_t + dt) if safe else 0.0

        if self.state == 'FAST':
            if corr < 0.65 or eff < 0.60:
                self.state = 'AVOID'
            elif eff < 1.50 or abs_tgt >= 9.5 or abs_st >= 8.5:
                self.state = 'BRAKE'
        else:
            if safe and self.clear_t >= 0.10:
                self.state = 'FAST'
            elif corr < 0.65 or eff < 0.60:
                self.state = 'AVOID'
            else:
                self.state = 'BRAKE'

        if self.state == 'FAST':
            tgt_spd = self.fast_speed
        elif self.state == 'AVOID':
            tgt_spd = self.avoid_speed
        else:
            dr = float(np.clip((eff - 0.65) / 0.85, 0.0, 1.0))
            ar = float(np.clip((max(abs_tgt, abs_st) - 7.5) / 15.0, 0.0, 0.65))
            tgt_spd = min(
                self.avoid_speed + (dr ** 1.4) * (self.fast_speed - self.avoid_speed),
                self.fast_speed - ar * (self.fast_speed - self.avoid_speed)
            )

        if ms_boost:
            tgt_spd = max(tgt_spd, self.msb_speed)

        spd_diff = tgt_spd - self.curr_speed
        max_step = (self.accel_limit if spd_diff > 0.0 else self.decel_limit) * dt
        self.curr_speed = float(np.clip(
            self.curr_speed + np.clip(spd_diff, -max_step, max_step),
            self.avoid_speed, self.fast_speed
        ))

        self.publish_drive(self.curr_speed, self.prev_steer)

        # --- 11. Diagnostic Log (5 Hz) ---
        if (now - self.last_log_t) >= 0.20:
            self.last_log_t = now
            flags = []
            if self.swing_side == 1:
                flags.append(f'SW_L({sw_l_dist:.2f}m/{math.degrees(sw_l_ang):.0f}d)')
            elif self.swing_side == -1:
                flags.append(f'SW_R({sw_r_dist:.2f}m/{math.degrees(sw_r_ang):.0f}d)')
            if hold_active:
                flags.append('HOLD')
            if ms_boost:
                flags.append('MSB')
            if used_fb:
                flags.append('FB')
            flag_str = ' '.join(flags) if flags else '-'
            self.get_logger().info(
                f'[{self.state:5s}] ERPM={self.curr_speed * self.erpm_per_mps:4.0f} '
                f'front={front_clear:.2f} L/R=({l_side:.2f}/{r_side:.2f}) '
                f'tgt={math.degrees(best_a):+5.1f} st={math.degrees(self.prev_steer):+5.1f} | {flag_str}'
            )


def main(args=None):
    rclpy.init(args=args)
    node = FastDisparityNodeV5()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_drive(0.0, 0.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
