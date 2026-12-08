"""ROS 없이 웹 도구를 시험하는 가짜 adapter. 차가 트랙을 도는 것처럼 텔레메트리를 만든다."""

import json
import math
import random
import time
from pathlib import Path

from schema import FIELDS

# 레포 race_params.yaml 값 근처의 기본값 (12/6 swath 판 항목 일부 포함)
DEFAULTS = {
    "/gap_planner": {"straight_speed": 2.0, "corner_speed": 1.2, "sharp_corner_speed": 0.6,
                     "front_slowdown_distance": 2.5, "front_stop_distance": 0.7, "smooth_speed": True,
                     "bubble_radius": 0.45, "swath_half_width": 0.25, "swath_squeeze_half_width": 0.19,
                     "swath_min_free": 0.3, "continuity_weight": 1.0, "use_disparity_extender": True,
                     "extender_half_width": 0.25, "disparity_threshold": 0.3, "center_tiebreak": True,
                     "heading_filter_alpha": 0.7, "field_of_view_deg": 180.0, "use_wall_follow": True,
                     "wf_require_both_walls": True, "corridor_half_width": 0.6, "wall_max_dist": 1.5,
                     "wf_blend_dist": 1.0, "obs_check_dist": 1.2, "obs_wall_margin": 0.15, "obs_min_points": 5,
                     "ftg_hold_time": 0.5, "corridor_side_max": 1.5, "side_window_min_deg": 60.0,
                     "side_window_max_deg": 90.0, "min_valid_range": 0.1, "median_window": 3,
                     "fill_gap_beams": 3, "publish_debug": True, "publish_debug_scan": False},
    "/lane_planner": {"speed_limit": 0.6, "single_side_penalty": 0.7, "lane_width_m": 0.8, "min_pixels": 30},
    "/mode_manager": {"force_mode": "AUTO", "lane_conf_high": 0.6, "lane_conf_low": 0.3, "gap_conf_high": 0.75,
                      "gap_conf_low": 0.25, "confirm_frames": 5, "transition_hold_time": 0.5,
                      "transition_speed_limit": 0.8},
    "/tracker": {"lane.v_max": 0.8, "lane.lookahead_l0": 0.6, "lane.lookahead_k": 0.3, "lane.lookahead_min": 0.6,
                 "lane.lookahead_max": 2.0, "gap.v_max": 2.0, "gap.lookahead_l0": 0.4, "gap.lookahead_k": 0.2,
                 "gap.lookahead_min": 0.4, "gap.lookahead_max": 1.5, "a_lat_max": 3.0, "a_brake": 3.0,
                 "max_accel": 2.0, "max_steering_rate": 3.0, "stop_margin": 0.3},
    "/safety_filter": {"ttc_threshold": 0.4, "lateral_margin": 0.05, "laser_to_front": 0.0, "max_speed": 3.0},
}
LIVE = {(f["node"], f["key"]) for f in FIELDS if f["live"]}


class MockAdapter:
    mode = "mock"

    def __init__(self, config):
        self.cfg = config
        self.params = json.loads(json.dumps(DEFAULTS))
        self.t0 = time.time()
        self.logs = []
        self.confirm = []        # (node, key, mono)

    def list_nodes(self):
        return sorted(self.params)

    def get_params(self, node, keys):
        vals = self.params.get(node)
        if vals is None:
            return False, {}, list(keys)
        return True, {k: vals[k] for k in keys if k in vals}, [k for k in keys if k not in vals]

    def set_params(self, node, kv):
        out = {}
        for k, v in kv.items():
            if k not in self.params.get(node, {}):
                out[k] = (False, "parameter not declared")
                continue
            self.params[node][k] = v
            out[k] = (True, "")
            if (node, k) in LIVE:   # 콜백이 있는 노드만 "param updated" 로그를 낸다
                self.confirm.append((node, k, time.monotonic()))
                self._log(node, "INFO", f"param updated: {k} = {v}")
        return out

    def confirmed_updates(self, node, keys, since):
        return {k for (n, k, t) in self.confirm if n == node and k in keys and t >= since}

    def _log(self, node, level, msg):
        self.logs.append({"time": time.strftime("%H:%M:%S"), "node": node.lstrip("/"), "level": level, "msg": msg})
        self.logs = self.logs[-200:]

    def telemetry(self):
        t = time.time() - self.t0
        lap = 80.0
        ph = t % lap
        in_lane = ph < 20.0
        mode = "LANE" if in_lane else "GAP"
        aeb = (not in_lane) and 45.0 < ph < 45.6
        if ph < 0.15:
            self._log("/mode_manager", "INFO", "mode -> LANE")
        if 20.0 <= ph < 20.15:
            self._log("/mode_manager", "INFO", "mode -> GAP (lane_conf=0.20, gap_conf=1.00)")
        vmax = self.params["/tracker"]["lane.v_max" if in_lane else "gap.v_max"]
        v = 0.0 if aeb else min(vmax, 0.6 + 0.4 * math.sin(t / 3.0) ** 2 + random.uniform(-0.05, 0.05))
        steer = 0.25 * math.sin(t / 2.3)
        return {
            "mode": mode, "safety": "AEB" if aeb else "OK",
            "odom_v": v, "cmd_speed": v, "cmd_steer": steer, "raw_speed": vmax * 0.8, "raw_steer": steer,
            "lane_conf": (0.7 + 0.1 * math.sin(t)) if in_lane else 0.1, "lane_n": 7 if in_lane else 0,
            "gap_conf": 0.0 if in_lane else 1.0, "gap_n": 8,
            "active_src": "LANE" if in_lane else "GAP", "target_x": 0.9, "target_y": steer * 0.8,
            "scan_front": 0.5 if aeb else 2.5 + math.sin(t), "scan_left": 0.55, "scan_right": 0.6,
            "battery_v": 11.6 - t * 0.0005,
            "rates": {"/scan": 10.0, "/odom": 50.0, "/plan/gap": 10.0, "/plan/lane": 15.8 if in_lane else 15.5,
                      "/drive": 50.0, "/mode": 50.0},
        }

    def count_publishers(self, topic):
        return 1

    def publish_marker(self, text):
        self._log("/devkit", "INFO", f"marker {text}")

    def recent_logs(self, n):
        return self.logs[-n:]

    def start_bag(self, out_dir, topics):
        p = Path(out_dir)
        p.mkdir(parents=True)
        (p / "MOCK_NO_BAG.txt").write_text("mock 모드라 실제 bag 은 녹화하지 않았습니다.\n" + "\n".join(topics),
                                            encoding="utf-8")
        return {"dir": out_dir, "mock": True}

    def stop_bag(self, handle):
        return {"dir": handle["dir"], "mock": True, "returncode": 0}

    def close(self):
        pass
