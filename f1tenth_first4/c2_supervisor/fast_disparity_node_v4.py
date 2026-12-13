#!/usr/bin/env python3
"""F1TENTH Reactive Node v4.4 (Avoid First -> Beside-Gated 1.0m Hug / Gradual Unwind)"""
import math
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import LaserScan
from ackermann_msgs.msg import AckermannDriveStamped


class FastDisparityNodeV4(Node):
    def __init__(self):
        super().__init__("fast_disparity_node_v4")
        params = {
            "fast_erpm": 8000.0,
            "avoid_erpm": 3100.0,
            "speed_to_erpm_gain": 4614.0,
            "brake_start_dist": 1.50,
            "avoid_dist": 0.65,
            "boost_front_dist": 1.35,
            "stop_bumper_dist": 0.03,
            "exit_hold_sec": 0.10,
            "accel_rate": 6.5,
            "decel_rate": 16.0,
            "wheelbase": 0.320,
            "car_width": 0.290,
            "front_tip_width": 0.200,
            "lidar_to_front": 0.160,
            "lidar_to_rear": 0.413,
            "safety_margin": 0.060,
            "narrow_safety_margin": 0.015,
            "narrow_fallback_dist": 0.95,
            "corridor_half_w": 0.155,
            "front_hug_dist": 1.00,
            "side_engage_dist": 0.28,
            "hug_steer_boost": 0.35,
            "hug_side_guard_dist": 0.055,
            "hug_side_zero_dist": 0.030,
            "hug_guard_min_front": 0.35,
            "alpha_hug": 0.88,
            "alpha_gradual_unwind": 0.45,
            "side_unwind_dist": 0.085,
            "side_zero_dist": 0.045,
            "align_min_corr": 0.90,
            "align_trigger_dist": 0.065,
            "align_steer_deg": 3.0,
            "near_wall_dist": 0.36,
            "near_bubble_max_deg": 18.0,
            "fov_deg": 105.0,
            "steer_fov_deg": 95.0,
            "max_eval_range": 6.0,
            "steer_eval_range": 2.5,
            "score_eval_range": 3.5,
            "disparity_thresh": 0.22,
            "inertia_bonus": 0.22,
            "max_steer_rad": 0.36,
            "straight_deadband_deg": 2.5,
            "alpha_turn_in": 0.72,
            "alpha_counter": 0.80,
            "alpha_unwind": 0.88,
            "calib_frames": 20,
            "calib_max_dist": 0.45,
            "cable_max_dist": 0.55,
        }
        for k, v in params.items():
            self.declare_parameter(k, v)

        p = lambda k: float(self.get_parameter(k).value)
        self.fast_erpm = p("fast_erpm")
        self.avoid_erpm = p("avoid_erpm")
        self.erpm_gain = max(p("speed_to_erpm_gain"), 100.0)
        self.fast_speed = self.fast_erpm / self.erpm_gain
        self.avoid_speed = self.avoid_erpm / self.erpm_gain

        self.brake_start_dist = p("brake_start_dist")
        self.avoid_dist = p("avoid_dist")
        self.boost_front_dist = p("boost_front_dist")
        self.stop_bumper_dist = p("stop_bumper_dist")
        self.exit_hold_sec = p("exit_hold_sec")
        self.accel_rate = p("accel_rate")
        self.decel_rate = p("decel_rate")

        self.wheelbase = p("wheelbase")
        self.half_width = p("car_width") / 2.0
        self.front_half_w = p("front_tip_width") / 2.0
        self.lidar_to_front = p("lidar_to_front")
        self.lidar_to_rear = p("lidar_to_rear")

        self.safety_margin = p("safety_margin")
        self.narrow_safety_margin = p("narrow_safety_margin")
        self.narrow_fallback_dist = p("narrow_fallback_dist")
        self.corridor_half_w = p("corridor_half_w")
        self.front_hug_dist = p("front_hug_dist")
        self.side_engage_dist = p("side_engage_dist")
        self.hug_steer_boost = p("hug_steer_boost")
        self.hug_side_guard_dist = p("hug_side_guard_dist")
        self.hug_side_zero_dist = p("hug_side_zero_dist")
        self.hug_guard_min_front = p("hug_guard_min_front")
        self.alpha_hug = p("alpha_hug")
        self.alpha_gradual_unwind = p("alpha_gradual_unwind")
        self.side_unwind_dist = p("side_unwind_dist")
        self.side_zero_dist = p("side_zero_dist")
        self.align_min_corr = p("align_min_corr")
        self.align_trigger_dist = p("align_trigger_dist")
        self.align_steer_rad = math.radians(p("align_steer_deg"))
        self.near_wall_dist = p("near_wall_dist")
        self.near_bubble_max_rad = math.radians(p("near_bubble_max_deg"))

        self.fov_rad = math.radians(p("fov_deg"))
        self.steer_fov_rad = math.radians(p("steer_fov_deg"))
        self.max_eval_range = p("max_eval_range")
        self.steer_eval_range = p("steer_eval_range")
        self.score_eval_range = p("score_eval_range")
        self.disparity_thresh = p("disparity_thresh")
        self.inertia_bonus = p("inertia_bonus")

        self.max_steer_rad = p("max_steer_rad")
        self.deadband_rad = math.radians(p("straight_deadband_deg"))
        self.alpha_turn_in = p("alpha_turn_in")
        self.alpha_counter = p("alpha_counter")
        self.alpha_unwind = p("alpha_unwind")
        self.calib_frames = max(0, int(self.get_parameter("calib_frames").value))
        self.calib_max_dist = p("calib_max_dist")
        self.cable_max_dist = p("cable_max_dist")

        self.state = "AVOID"
        self.obs_braking = False
        self.prev_target_rad = 0.0
        self.prev_steer = 0.0
        self.curr_speed = 0.0
        self.clear_since = None
        self.last_time = None
        self.last_log_time = 0.0
        self.calib_count = 0
        self.calib_hits = None
        self.static_mask = None

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.sub_scan = self.create_subscription(LaserScan, "/scan", self.scan_cb, qos)
        self.pub_drive = self.create_publisher(AckermannDriveStamped, "/drive", 10)
        self.get_logger().info(
            f"FastDisparityNodeV4.4 started | FAST={self.fast_erpm:.0f} AVOID={self.avoid_erpm:.0f} | "
            f"BESIDE<{self.side_engage_dist:.2f}m -> HUG<={self.front_hug_dist:.2f}m"
        )

    def _run_calibration(self, raw_r: np.ndarray, angles: np.ndarray) -> bool:
        if self.calib_frames <= 0 or self.static_mask is not None:
            return True
        n = raw_r.shape[0]
        if self.calib_hits is None or self.calib_hits.shape[0] != n:
            self.calib_hits = np.zeros(n, dtype=np.int32)
            self.calib_count = 0

        xs, ys = raw_r * np.cos(angles), raw_r * np.sin(angles)
        in_body = (
            np.isfinite(raw_r)
            & (raw_r > 0.01)
            & (raw_r < self.calib_max_dist)
            & (xs >= -(self.lidar_to_rear + 0.02))
            & (xs <= (self.lidar_to_front - 0.005))
            & (np.abs(ys) <= (self.half_width + 0.015))
        )
        self.calib_hits += in_body.astype(np.int32)
        self.calib_count += 1

        stop = AckermannDriveStamped()
        stop.header.stamp = self.get_clock().now().to_msg()
        stop.header.frame_id = "base_link"
        self.pub_drive.publish(stop)

        if self.calib_count >= self.calib_frames:
            mask = self.calib_hits >= int(self.calib_frames * 0.7)
            if int(np.sum(mask)) > int(n * 0.25):
                mask = np.zeros(n, dtype=bool)
            self.static_mask = mask
            self.get_logger().info(f"Calibration done: masked {int(np.sum(mask))} beams")
            return True
        return False

    def _preprocess_lidar(self, msg: LaserScan):
        r = np.asarray(msg.ranges, dtype=np.float32)
        n = r.shape[0]
        angles = msg.angle_min + np.arange(n, dtype=np.float32) * msg.angle_increment
        if msg.angle_increment < 0.0:
            r, angles = r[::-1], angles[::-1]
        if not self._run_calibration(r, angles):
            return None

        r_min, r_max = max(msg.range_min, 0.08), min(msg.range_max, 10.0)
        xs_raw, ys_raw = r * np.cos(angles), r * np.sin(angles)
        self_body = (
            np.isfinite(r)
            & (r > 0.01)
            & (xs_raw >= -(self.lidar_to_rear + 0.01))
            & (xs_raw <= (self.lidar_to_front - 0.005))
            & (np.abs(ys_raw) <= (self.half_width + 0.005))
        )
        if self.static_mask is not None and self.static_mask.shape[0] == n:
            self_body |= self.static_mask

        front_cone = np.abs(angles) <= math.radians(12.0)
        raw_inv = front_cone & (~self_body) & ((~np.isfinite(r)) | (r < r_min))
        blind_cnt = int(
            np.sum(front_cone & (~self_body) & (np.isnan(r) | ((r > 0.0) & (r < r_min))))
        )

        r_clean = np.where(np.isposinf(r), r_max, r)
        valid = np.isfinite(r_clean) & (r_clean >= r_min) & (~self_body)
        if np.any(valid):
            idx = np.arange(n)
            r_clean = np.interp(
                idx, idx[valid], np.clip(r_clean[valid], r_min, r_max)
            ).astype(np.float32)
        else:
            r_clean = np.full(n, r_max, dtype=np.float32)
        if blind_cnt >= 5:
            r_clean[raw_inv] = self.lidar_to_front

        if n > 6:
            bg = np.minimum(np.roll(r_clean, 2), np.roll(r_clean, -2))
            spike = (r_clean < self.cable_max_dist) & ((bg - r_clean) > 0.35)
            spike[:2], spike[-2:] = False, False
            if np.any(spike) and np.any(~spike):
                idx = np.arange(n)
                r_clean = np.interp(idx, idx[~spike], r_clean[~spike]).astype(np.float32)

        xs_all, ys_all = r_clean * np.cos(angles), r_clean * np.sin(angles)

        # 순수 차체 옆면 구간(뒷범퍼~앞범퍼 직전)에 들어온 장애물만 측정
        along = (xs_all >= -(self.lidar_to_rear + 0.02)) & (
            xs_all <= (self.lidar_to_front - 0.01)
        )
        l_pts = along & (ys_all > (self.half_width + 0.005))
        r_pts = along & (ys_all < -(self.half_width + 0.005))
        l_side = (
            float(np.percentile(ys_all[l_pts] - self.half_width, 5))
            if np.any(l_pts)
            else 1.5
        )
        r_side = (
            float(np.percentile((-ys_all[r_pts]) - self.half_width, 5))
            if np.any(r_pts)
            else 1.5
        )

        ahead = (xs_all > (self.lidar_to_front + 0.05)) & (
            xs_all <= (self.lidar_to_front + 0.45)
        )
        lf_pts = ahead & (ys_all > (self.half_width + 0.005)) & (ys_all <= 0.45)
        rf_pts = ahead & (ys_all < -(self.half_width + 0.005)) & (ys_all >= -0.45)
        l_front = (
            float(np.percentile(ys_all[lf_pts] - self.half_width, 10))
            if np.any(lf_pts)
            else 1.5
        )
        r_front = (
            float(np.percentile((-ys_all[rf_pts]) - self.half_width, 10))
            if np.any(rf_pts)
            else 1.5
        )

        fov = np.abs(angles) <= self.fov_rad
        return (
            r_clean[fov],
            angles[fov],
            max(abs(msg.angle_increment), 1e-4),
            l_side,
            r_side,
            l_front,
            r_front,
        )

    def _apply_disparity_extender(
        self, ranges: np.ndarray, angles: np.ndarray, ang_inc: float, tight: bool = False
    ) -> np.ndarray:
        r_clip = np.clip(ranges, 0.0, self.max_eval_range)
        ext = r_clip.copy()
        n = ext.shape[0]

        for idx in np.where(np.abs(np.diff(r_clip)) > self.disparity_thresh)[0]:
            d1, d2 = r_clip[idx], r_clip[idx + 1]
            closer = min(d1, d2)
            if closer <= 0.05:
                continue
            if tight:
                eff_half_w = self.half_width + self.narrow_safety_margin
                pad = int(math.ceil(math.atan2(eff_half_w, closer) / ang_inc))
            else:
                eff_half_w = self.half_width + min(
                    self.safety_margin, 0.025 + 0.08 * closer
                )
                pad = int(math.ceil(math.atan2(eff_half_w, closer) / ang_inc)) + 1
            if d1 < d2:
                ext[idx + 1 : min(n, idx + 1 + pad)] = np.minimum(
                    ext[idx + 1 : min(n, idx + 1 + pad)], closer
                )
            else:
                ext[max(0, idx - pad) : idx + 1] = np.minimum(
                    ext[max(0, idx - pad) : idx + 1], closer
                )

        if not tight:
            max_bubble_pad = max(2, int(math.ceil(self.near_bubble_max_rad / ang_inc)))
            near_mask = (
                (r_clip > 0.05)
                & (r_clip < self.near_wall_dist)
                & (np.abs(angles) >= math.radians(18.0))
                & (np.abs(angles) <= math.radians(85.0))
            )
            for idx in np.where(near_mask)[0]:
                d = float(r_clip[idx])
                raw_pad = int(math.ceil(math.atan2(self.half_width + 0.03, d) / ang_inc))
                pad = min(max_bubble_pad, raw_pad)
                if angles[idx] > 0.0:
                    s = max(0, idx - pad)
                    ext[s : idx + 1] = np.minimum(ext[s : idx + 1], d)
                else:
                    e = min(n, idx + 1 + pad)
                    ext[idx:e] = np.minimum(ext[idx:e], d)

        return ext

    def _compute_corridor_clearance(
        self, r_fov: np.ndarray, ext: np.ndarray, angles: np.ndarray
    ):
        xs_raw, ys_raw = r_fov * np.cos(angles), r_fov * np.sin(angles)
        f_hit = (
            (xs_raw >= self.lidar_to_front)
            & (np.abs(ys_raw) <= self.front_half_w)
            & (np.abs(angles) <= math.radians(25.0))
        )
        bumper = (
            max(0.0, float(np.percentile(xs_raw[f_hit], 10)) - self.lidar_to_front)
            if np.any(f_hit)
            else 3.0
        )

        in_raw_corr = (xs_raw >= self.lidar_to_front) & (
            np.abs(ys_raw) <= (self.half_width + 0.02)
        )
        raw_corr = (
            max(0.0, float(np.percentile(xs_raw[in_raw_corr], 5)) - self.lidar_to_front)
            if np.any(in_raw_corr)
            else bumper
        )

        xs, ys = ext * np.cos(angles), ext * np.sin(angles)
        in_corr = (xs >= self.lidar_to_front) & (np.abs(ys) <= self.corridor_half_w)
        ext_corr = (
            max(0.0, float(np.min(xs[in_corr])) - self.lidar_to_front)
            if np.any(in_corr)
            else bumper
        )
        corr = min(bumper, max(ext_corr, raw_corr * 0.90))

        in_buf = (
            (xs >= self.lidar_to_front)
            & (np.abs(ys) <= (self.corridor_half_w + 0.03))
            & (xs <= 2.0)
        )
        if np.any(in_buf):
            buf_dist = max(0.0, float(np.min(xs[in_buf])) - self.lidar_to_front) + 0.20
            eff = min(corr, max(buf_dist, raw_corr * 0.90))
        else:
            eff = corr
        return bumper, corr, eff

    def _can_steer_escape(
        self, r_fov: np.ndarray, angles: np.ndarray, tgt_rad: float, st_rad: float
    ) -> bool:
        if abs(st_rad) < math.radians(10.0) or (tgt_rad * st_rad) <= 0.0:
            return False
        if st_rad < 0.0:
            cone = (angles >= math.radians(-50.0)) & (angles <= math.radians(-8.0))
        else:
            cone = (angles >= math.radians(8.0)) & (angles <= math.radians(50.0))
        if not np.any(cone):
            return False
        cone_clear = float(np.percentile(r_fov[cone], 20)) - self.lidar_to_front
        return cone_clear >= 0.12

    def _select_best_angle(
        self, ext: np.ndarray, angles: np.ndarray, ang_inc: float, l_side: float, r_side: float
    ) -> float:
        fwd = np.abs(angles) <= self.steer_fov_rad
        ext_fwd = ext[fwd]
        ang_fwd = angles[fwd]

        ext_steer = np.minimum(ext_fwd, self.steer_eval_range)
        ext_score = np.minimum(ext_fwd, self.score_eval_range)
        raw_max = float(np.max(ext_fwd))
        max_d = float(np.max(ext_steer))
        min_d = float(np.min(ext_steer))

        if max_d <= 0.45 or (max_d - min_d) < 0.20:
            best_a = self.max_steer_rad if l_side >= r_side else -self.max_steer_rad
            self.prev_target_rad = best_a
            return best_a

        if raw_max >= 3.0 and max_d >= 2.2:
            gap_thresh = min(max_d * 0.85, 2.10)
        else:
            gap_thresh = min(max_d * 0.85, max(0.65, max_d * 0.68))

        padded = np.concatenate(([False], ext_steer >= gap_thresh, [False]))
        diff = np.diff(padded.astype(np.int8))
        starts, ends = np.where(diff == 1)[0], np.where(diff == -1)[0]
        if starts.size == 0:
            return float(ang_fwd[int(np.argmax(ext_steer))])

        cands = []
        min_w = max(2, int(math.radians(3.0) / ang_inc))
        for s, e in zip(starts, ends):
            seg_len = int(e - s)
            if seg_len < min_w and starts.size > 1:
                continue
            seg_steer = ext_steer[s:e]
            seg_score = ext_score[s:e]
            seg_ang = ang_fwd[s:e]
            dp = np.concatenate(
                ([False], seg_steer >= (float(np.max(seg_steer)) * 0.90), [False])
            )
            dd = np.diff(dp.astype(np.int8))
            ds, de = np.where(dd == 1)[0], np.where(dd == -1)[0]
            if ds.size > 0:
                best_sub = int(np.argmax(de - ds))
                aim = float(seg_ang[(ds[best_sub] + de[best_sub] - 1) // 2])
            else:
                aim = float(seg_ang[seg_len // 2])
            score = (seg_len * ang_inc) * (
                0.55 * float(np.mean(seg_score)) + 0.45 * float(np.percentile(seg_score, 85))
            )
            cands.append((score, aim))

        if not cands:
            return float(ang_fwd[int(np.argmax(ext_steer))])
        cands.sort(key=lambda x: x[0], reverse=True)
        best_s, best_a = cands[0]

        if len(cands) >= 2 and abs(self.prev_target_rad) > math.radians(3.0):
            if (best_a * self.prev_target_rad) < 0.0:
                for cand_s, cand_a in cands[1:]:
                    if (cand_a * self.prev_target_rad) > 0.0:
                        if cand_s * (1.0 + self.inertia_bonus) > best_s:
                            best_a = cand_a
                        break

        self.prev_target_rad = best_a
        return best_a

    def _apply_side_unwind(self, raw: float, l_side: float, r_side: float):
        side_unwinding = False
        span = max(self.side_unwind_dist - self.side_zero_dist, 0.01)
        if l_side < self.side_unwind_dist and raw > 0.0:
            side_unwinding = True
            if l_side <= self.side_zero_dist:
                raw = 0.0
            else:
                ratio = ((l_side - self.side_zero_dist) / span) ** 1.5
                raw = min(raw, max(0.0, self.prev_steer) * ratio)
        elif r_side < self.side_unwind_dist and raw < 0.0:
            side_unwinding = True
            if r_side <= self.side_zero_dist:
                raw = 0.0
            else:
                ratio = ((r_side - self.side_zero_dist) / span) ** 1.5
                raw = max(raw, min(0.0, self.prev_steer) * ratio)
        return raw, side_unwinding

    def _compute_steer(
        self,
        target_rad: float,
        bumper: float,
        corridor_dist: float,
        eff_dist: float,
        l_side: float,
        r_side: float,
        l_front: float,
        r_front: float,
    ):
        raw = float(np.clip(target_rad, -self.max_steer_rad, self.max_steer_rad))
        front_dist = min(bumper, corridor_dist)

        # 진짜 장애물/벽 때문에 감속하는 상황인지 추적
        if (eff_dist < self.brake_start_dist) or (corridor_dist < self.brake_start_dist):
            self.obs_braking = True
        elif (
            self.state == "FAST"
            and corridor_dist >= self.boost_front_dist
            and abs(self.prev_steer) < math.radians(5.0)
        ):
            self.obs_braking = False

        # 장애물이 실제로 차 옆에 들어왔는지 판별
        obs_on_left = l_side < self.side_engage_dist
        obs_on_right = r_side < self.side_engage_dist
        obs_beside = obs_on_left or obs_on_right
        turn_dir = raw if abs(raw) > self.deadband_rad else self.prev_steer
        obs_beside_inside = (obs_on_left and turn_dir > 0.0) or (
            obs_on_right and turn_dir < 0.0
        )

        side_unwinding = False
        hugging = False
        gradual_unwind = False
        steer_mode = ""

        if self.obs_braking and obs_beside:
            # 2단계: 장애물이 차 옆에 있을 때만 정면 1.0m 기준으로 감기(HUG) vs 서서히 풀기(UNW) 결정
            if front_dist <= self.front_hug_dist:
                hugging = True
                steer_mode = "HUG"
                if obs_beside_inside and abs(raw) > self.deadband_rad:
                    closeness = float(
                        np.clip(
                            (self.front_hug_dist - front_dist)
                            / max(self.front_hug_dist - 0.25, 0.35),
                            0.0,
                            1.0,
                        )
                    )
                    hug_gain = 1.0 + self.hug_steer_boost * closeness
                    raw = float(
                        np.clip(raw * hug_gain, -self.max_steer_rad, self.max_steer_rad)
                    )
                # 정면에 여유(>35cm)가 있을 때 옆 장애물에 3~5.5cm로 긁히는 것만 최소 차단
                if front_dist > self.hug_guard_min_front:
                    g_span = max(self.hug_side_guard_dist - self.hug_side_zero_dist, 0.01)
                    if l_side <= self.hug_side_guard_dist and raw > 0.0:
                        if l_side <= self.hug_side_zero_dist:
                            raw = 0.0
                        else:
                            raw = min(
                                raw,
                                max(0.0, self.prev_steer)
                                * ((l_side - self.hug_side_zero_dist) / g_span),
                            )
                    elif r_side <= self.hug_side_guard_dist and raw < 0.0:
                        if r_side <= self.hug_side_zero_dist:
                            raw = 0.0
                        else:
                            raw = max(
                                raw,
                                min(0.0, self.prev_steer)
                                * ((r_side - self.hug_side_zero_dist) / g_span),
                            )
            else:
                # 정면 1.0m 초과(개방): 장애물이 옆에 있으므로 서서히 풀기
                gradual_unwind = True
                steer_mode = "UNW"
                raw, side_unwinding = self._apply_side_unwind(raw, l_side, r_side)
        else:
            # 1단계(장애물이 아직 앞에 있음) 또는 일반 FAST 주행: 장애물 먼저 깔끔하게 회피
            raw, side_unwinding = self._apply_side_unwind(raw, l_side, r_side)

        if corridor_dist >= self.align_min_corr and not hugging:
            l_close = min(l_side, l_front)
            r_close = min(r_side, r_front)
            if (
                l_side < 0.14
                and l_close < self.align_trigger_dist
                and l_front < (l_side - 0.012)
                and r_side > 0.16
            ):
                side_unwinding = True
                raw = min(raw, -self.align_steer_rad)
            elif (
                r_side < 0.14
                and r_close < self.align_trigger_dist
                and r_front < (r_side - 0.012)
                and l_side > 0.16
            ):
                side_unwinding = True
                raw = max(raw, self.align_steer_rad)

        if (
            self.state == "FAST"
            and corridor_dist >= self.boost_front_dist
            and not side_unwinding
            and abs(raw) <= self.deadband_rad
        ):
            raw = 0.0

        prev = self.prev_steer
        same = (raw * prev) >= 0.0
        if hugging:
            alpha = self.alpha_hug
        elif same and (abs(raw) >= abs(prev)):
            alpha = self.alpha_turn_in
        elif (not same) and (abs(raw) > self.deadband_rad):
            alpha = (
                max(self.alpha_counter, 0.85)
                if corridor_dist < (self.avoid_dist + 0.35)
                else self.alpha_counter
            )
        else:
            if gradual_unwind:
                alpha = self.alpha_gradual_unwind
            else:
                alpha = 0.95 if side_unwinding else self.alpha_unwind

        self.prev_steer = alpha * raw + (1.0 - alpha) * prev
        return self.prev_steer, steer_mode

    def _compute_speed(
        self,
        bumper: float,
        corr: float,
        eff: float,
        tgt_rad: float,
        st_rad: float,
        can_escape: bool,
    ) -> float:
        now = time.monotonic()
        if bumper <= self.stop_bumper_dist and not can_escape:
            self.state, self.curr_speed, self.clear_since, self.last_time = (
                "STOP",
                0.0,
                None,
                now,
            )
            return 0.0

        abs_tgt, abs_st = abs(math.degrees(tgt_rad)), abs(math.degrees(st_rad))
        safe = (
            corr >= self.boost_front_dist
            and eff >= (self.boost_front_dist - 0.10)
            and abs_tgt <= 7.5
            and abs_st <= 6.5
        )
        self.clear_since = (
            (now if self.clear_since is None else self.clear_since) if safe else None
        )

        if self.state == "FAST":
            if corr < self.avoid_dist or eff < (self.avoid_dist - 0.05):
                self.state = "AVOID"
            elif eff < self.brake_start_dist or abs_tgt >= 9.5 or abs_st >= 8.5:
                self.state = "BRAKE"
        else:
            if (
                safe
                and (self.clear_since is not None)
                and ((now - self.clear_since) >= self.exit_hold_sec)
            ):
                self.state = "FAST"
            elif corr < self.avoid_dist or eff < (self.avoid_dist - 0.05):
                self.state = "AVOID"
            else:
                self.state = "BRAKE"

        if self.state == "FAST":
            tgt_spd = self.fast_speed
        elif self.state == "AVOID":
            tgt_spd = self.avoid_speed
        else:
            dr = np.clip(
                (eff - self.avoid_dist) / max(self.brake_start_dist - self.avoid_dist, 0.1),
                0.0,
                1.0,
            )
            ar = np.clip((max(abs_tgt, abs_st) - 7.5) / 15.0, 0.0, 0.65)
            tgt_spd = min(
                self.avoid_speed + (dr ** 1.4) * (self.fast_speed - self.avoid_speed),
                self.fast_speed - ar * (self.fast_speed - self.avoid_speed),
            )

        if self.last_time is None:
            self.last_time, self.curr_speed = now, tgt_spd
            return float(tgt_spd)
        dt = min(max(now - self.last_time, 0.005), 0.10)
        self.last_time = now
        diff = tgt_spd - self.curr_speed
        step = (self.accel_rate if diff > 0.0 else self.decel_rate) * dt
        self.curr_speed += float(np.clip(diff, -step, step))
        return float(np.clip(self.curr_speed, self.avoid_speed, self.fast_speed))

    def scan_cb(self, msg: LaserScan):
        pre = self._preprocess_lidar(msg)
        if pre is None:
            return
        r_clean, angles, ang_inc, l_side, r_side, l_front, r_front = pre
        if r_clean.size < 10:
            return

        ext = self._apply_disparity_extender(r_clean, angles, ang_inc, tight=False)
        bumper, corr, eff = self._compute_corridor_clearance(r_clean, ext, angles)

        raw_max = float(np.max(np.minimum(r_clean, self.max_eval_range)))
        ext_max = float(np.max(ext))
        used_fallback = False
        ext_for_steer = ext
        if (ext_max < self.narrow_fallback_dist) and ((raw_max - ext_max) > 0.30):
            ext_tight = self._apply_disparity_extender(
                r_clean, angles, ang_inc, tight=True
            )
            if float(np.max(ext_tight)) > (ext_max + 0.12):
                ext_for_steer = ext_tight
                used_fallback = True

        tgt = self._select_best_angle(ext_for_steer, angles, ang_inc, l_side, r_side)
        st, steer_mode = self._compute_steer(
            tgt, bumper, corr, eff, l_side, r_side, l_front, r_front
        )
        can_escape = self._can_steer_escape(r_clean, angles, tgt, st)
        spd = self._compute_speed(bumper, corr, eff, tgt, st, can_escape)

        cmd = AckermannDriveStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = "base_link"
        cmd.drive.steering_angle, cmd.drive.speed = st, spd
        self.pub_drive.publish(cmd)

        now = time.monotonic()
        if now - self.last_log_time >= 0.20:
            self.last_log_time = now
            tags = "".join(
                t for t in (" FB" if used_fallback else "", f" {steer_mode}" if steer_mode else "")
            )
            self.get_logger().info(
                f"[{self.state:5s}{tags}] bmp={bumper:.2f}m corr={corr:.2f}m | side=({l_side:.2f},{r_side:.2f}) | "
                f"tgt={math.degrees(tgt):+5.1f} st={math.degrees(st):+5.1f} | erpm={spd*self.erpm_gain:.0f}"
            )


def main(args=None):
    rclpy.init(args=args)
    node = FastDisparityNodeV4()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
