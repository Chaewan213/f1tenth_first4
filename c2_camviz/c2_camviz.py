#!/usr/bin/env python3
"""c2 카메라(차선) 주행 실시간 보기 — 카메라 영상, 모델 목표점, 차선 신뢰도 계산 과정, 조향, 모드 전환 조건.

차량에 아무 명령도 내지 않는다 (구독만). c2_viz(라이다, 8090)와 같이 띄워도 됨.

Jetson (c2 주행을 띄운 상태에서, 새 창):
    bash ~/c2_camviz/c2_camviz.sh                 # http://<Jetson IP>:8091, ~/c2_camviz_rec/ 에 자동 저장
    bash ~/c2_camviz/c2_camviz.sh --no-record     # 저장 안 함
Mac (ROS 없이 저장본 다시 보기, 폴더째 받아서):
    python3 c2_camviz.py --replay <c2_camviz_rec/시각 폴더>   # http://localhost:8091

모델 폴더(model_dir), 차선 HSV·윈도우 값, tracker 값, 전환 기준(lane_high 등)은
실행 중인 lane_planner·tracker·command_router 노드에서 3초마다 직접 읽는다.

화면
  카메라: 왜곡 보정 영상(모델 입력과 같은 640x400). 초록 = 모델이 보는 바닥 범위, 파랑 = 직진,
    흰 점선 = 1 m 앞, 빨강 = 모델 목표점, 노랑 X = HSV 테이프로 계산한 1 m 앞 차선 가운데,
    하늘색 = 카메라 명령(tracker) 조향으로 갈 길, 초록 굵은 선 = 실제 /drive 조향으로 갈 길
  BEV: 왼쪽 = 모델 입력 BEV + 신뢰도 계산 창(초록 = 테이프 잡힘, 빨강 = 못 잡음), 오른쪽 = HSV 노란색 마스크
  오른쪽 패널: 모드·전환 조건 체크, 코너 진단(모델 y vs HSV y, 조향 포화·지연), 토픽 주기·지연
  아래: 최근 20 s 그래프 (좌우 목표, 조향, 신뢰도·전환 기준, 모드 띠)
"""
import argparse
import hashlib
import json
import math
import threading
import time
from collections import deque
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent

# lane_planner(C-2 car_model_backend) 와 같은 Bayer 변환
BAYER_TO_BGR = {
    'bayer_rggb8': cv2.COLOR_BayerBG2BGR, 'bayer_bggr8': cv2.COLOR_BayerRG2BGR,
    'bayer_gbrg8': cv2.COLOR_BayerGR2BGR, 'bayer_grbg8': cv2.COLOR_BayerGB2BGR,
}
_R_VC = np.array([[0.0, -1.0, 0.0], [0.0, 0.0, -1.0], [1.0, 0.0, 0.0]])

# 실행 중인 노드에서 못 읽었을 때 쓰는 값 (팀 race_params.yaml / c2 기본값)
DEFAULT_LANE = {'hsv_low': [18, 50, 60], 'hsv_high': [36, 255, 255], 'n_windows': 10,
                'window_margin': 40, 'min_pixels': 30, 'model_dir': '', 'speed_limit': None}
DEFAULT_TRACKER = {'wheelbase': 0.33, 'max_steering_angle': 0.4189, 'max_steering_rate': 3.0,
                   'lane.lookahead_k': 0.3, 'lane.lookahead_l0': 0.6, 'lane.lookahead_min': 0.6,
                   'lane.lookahead_max': 2.0, 'lane.v_max': None, 'a_lat_max': 3.0}
DEFAULT_ROUTER = {'requested_mode': None, 'lane_high': 0.55, 'lane_low': 0.30, 'confirm_frames': 5}


def finite(x, default=None):
    try:
        x = float(x)
    except (TypeError, ValueError):
        return default
    return x if math.isfinite(x) else default


def rnd(x, d=3):
    x = finite(x)
    return None if x is None else round(x, d)


def to_bgr(msg):
    """ROS Image (또는 같은 필드를 가진 객체) -> BGR uint8. 줄 끝 패딩(step) 처리."""
    enc = msg.encoding.lower()
    ch = 3 if enc in ('bgr8', 'rgb8') else 1
    h, w, step = int(msg.height), int(msg.width), int(msg.step)
    rows = np.frombuffer(bytes(msg.data) if not isinstance(msg.data, (bytes, bytearray, memoryview, np.ndarray))
                         else msg.data, np.uint8).reshape(h, step)[:, :w * ch]
    if enc in BAYER_TO_BGR:
        return cv2.cvtColor(rows, BAYER_TO_BGR[enc])
    if enc == 'mono8':
        return cv2.cvtColor(rows, cv2.COLOR_GRAY2BGR)
    img = rows.reshape(h, w, 3)
    return cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if enc == 'rgb8' else img.copy()


def camera_pose_from_h(H_i2g, K_cam):
    """H_i2g 를 만든 카메라 (높이 m, 후륜축->카메라 x m, pitch 도). 수업 real.ground_homography 의 역."""
    M = np.linalg.inv(K_cam) @ np.linalg.inv(H_i2g)
    for lam in (np.linalg.norm(M[:, 0]), -np.linalg.norm(M[:, 0])):
        r0, r1, t = M[:, 0] / lam, M[:, 1] / lam, M[:, 2] / lam
        R = np.column_stack([r0, r1, np.cross(r0, r1)])
        c = -R.T @ t
        if c[2] > 0:
            Rx = R @ _R_VC.T
            return float(c[2]), float(c[0]), float(np.degrees(np.arctan2(Rx[2, 1], Rx[1, 1])))
    return float('nan'), float('nan'), float('nan')


class Bundle:
    """car_model 폴더: 보정 영상(640x400)·BEV 만드는 법과 바닥 좌표 변환. 모델은 안 돌림."""

    def __init__(self, model_dir):
        d = Path(model_dir).expanduser()
        self.dir = str(d)
        man = json.loads((d / 'checkpoint.json').read_text(encoding='utf-8'))
        cfg = man['config']
        h = hashlib.sha256()
        with (d / 'model.onnx').open('rb') as fh:
            for block in iter(lambda: fh.read(1 << 20), b''):
                h.update(block)
        self.sha_ok = h.hexdigest() == man.get('sha256')
        self.arch = cfg.get('model', {}).get('arch', '?')
        self.created = man.get('created_utc', '?')
        import yaml
        ost = yaml.safe_load((d / 'ost.yaml').read_text(encoding='utf-8'))
        self.K = np.array(ost['camera_matrix']['data'], float).reshape(3, 3)
        self.D = np.array(ost['distortion_coefficients']['data'], float)
        self.src_size = (int(ost['image_width']), int(ost['image_height']))
        cam = cfg['camera']
        self.cam_size = (int(cam['image_width']), int(cam['image_height']))
        self.H = np.load(d / 'H_i2g.npy', allow_pickle=False).astype(float)
        self.Hinv = np.linalg.inv(self.H)
        b = cfg['bev']
        self.res = float(b['resolution_m'])
        self.x_range = [float(v) for v in b['x_range_m']]
        self.y_range = [float(v) for v in b['y_range_m']]
        self.bev_h = int(round((self.x_range[1] - self.x_range[0]) / self.res))
        self.bev_w = int(round((self.y_range[1] - self.y_range[0]) / self.res))
        self.origin_u = self.y_range[1] / self.res          # lane_planner car_model.lane_params 와 같음
        self.origin_v = self.x_range[1] / self.res
        self.floor = tuple(int(c) for c in cfg.get('lane', {}).get('color_floor', (0, 0, 0)))
        ground_to_bev = np.array([[0.0, -1.0 / self.res, self.origin_u],
                                  [-1.0 / self.res, 0.0, self.origin_v],
                                  [0.0, 0.0, 1.0]])
        self.image_to_bev = ground_to_bev @ self.H
        Kc = np.diag([self.cam_size[0] / self.src_size[0], self.cam_size[1] / self.src_size[1], 1.0]) @ self.K
        self.pose = camera_pose_from_h(self.H, Kc)
        # 화면용: 절반 해상도로 보정 (모델 입력과 보기에는 같음, Jetson 부담 적음)
        self.half = (self.src_size[0] // 2, self.src_size[1] // 2)
        Kh = np.diag([0.5, 0.5, 1.0]) @ self.K
        self.maps_half = cv2.initUndistortRectifyMap(Kh, self.D, None, Kh, self.half, cv2.CV_32FC1)
        x_cam = self.pose[1] if math.isfinite(self.pose[1]) else 0.27
        self.x_near = max(self.x_range[0], x_cam + 0.25)    # 카메라 바로 밑·뒤는 투영 안 함

    def camsim(self, bgr):
        if bgr.shape[1] != self.src_size[0] or bgr.shape[0] != self.src_size[1]:
            bgr = cv2.resize(bgr, self.src_size, interpolation=cv2.INTER_AREA)
        und = cv2.remap(cv2.resize(bgr, self.half, interpolation=cv2.INTER_AREA), *self.maps_half,
                        interpolation=cv2.INTER_LINEAR)
        return cv2.resize(und, self.cam_size, interpolation=cv2.INTER_AREA)

    def bev(self, cam640):
        return cv2.warpPerspective(cam640, self.image_to_bev, (self.bev_w, self.bev_h), flags=cv2.INTER_NEAREST,
                                   borderMode=cv2.BORDER_CONSTANT, borderValue=self.floor)

    def ground_to_px(self, xy):
        p = np.column_stack([np.asarray(xy, float).reshape(-1, 2), np.ones(len(xy))]) @ self.Hinv.T
        return p[:, :2] / p[:, 2:3]

    def ground_to_bev(self, xy):
        xy = np.asarray(xy, float).reshape(-1, 2)
        return np.column_stack([self.origin_u - xy[:, 1] / self.res, self.origin_v - xy[:, 0] / self.res])

    def info(self):
        h, x, p = self.pose
        return {'dir': self.dir, 'arch': self.arch, 'created': self.created, 'sha_ok': self.sha_ok,
                'pose': {'height_m': rnd(h), 'x_m': rnd(x), 'pitch_deg': rnd(p, 2)},
                'bev': [self.bev_w, self.bev_h], 'res': self.res}


# ---------------- 차선 신뢰도 (lane_planner lane_core 와 같은 계산) ----------------

def lane_mask(bev_bgr, lo, hi):
    hsv = cv2.cvtColor(bev_bgr, cv2.COLOR_BGR2HSV)
    return cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))


def sliding_windows(mask, n_windows, margin, min_pixels):
    """lane_core.sliding_window_fit 과 같은 계산 + 창 위치·성공 여부를 같이 돌려줌.

    반환: [왼쪽, 오른쪽] 각각 {'base', 'wins': [(u0, v0, u1, v1, hit)], 'fit', 'ratio'}
    BEV 왼쪽 절반(u < 가운데)에서 찾은 것이 차량 왼쪽(+y) 테이프.
    """
    h, w = mask.shape[:2]
    hist = np.sum(mask[h // 2:, :] > 0, axis=0)
    mid = w // 2
    bases = []
    for lo, hi in ((0, mid), (mid, w)):
        seg = hist[lo:hi]
        bases.append(lo + int(np.argmax(seg)) if seg.size and seg.max() > 0 else None)
    ys, xs = np.nonzero(mask)
    win_h = h // n_windows
    sides = []
    for base in bases:
        side = {'base': base, 'wins': [], 'fit': None, 'ratio': 0.0}
        if base is None:
            sides.append(side)
            continue
        cur, idx_all, hits = base, [], 0
        for k in range(n_windows):
            y_hi = h - k * win_h
            y_lo = y_hi - win_h
            sel = (ys >= y_lo) & (ys < y_hi) & (xs >= cur - margin) & (xs < cur + margin)
            idx = np.flatnonzero(sel)
            hit = idx.size >= min_pixels
            side['wins'].append((cur - margin, y_lo, cur + margin, y_hi, bool(hit)))
            if hit:
                hits += 1
                cur = int(np.mean(xs[idx]))
            idx_all.append(idx)
        idx_cat = np.concatenate(idx_all) if idx_all else np.array([], dtype=int)
        if idx_cat.size >= 3 * min_pixels and hits >= 2:
            side['fit'] = np.polyfit(ys[idx_cat], xs[idx_cat], 2)
            side['ratio'] = hits / n_windows
        sides.append(side)
    return sides


def confidence(lr, rr):
    """lane_core.lane_visibility: 한쪽만 보이면 그쪽 비율, 둘 다면 평균."""
    return float(np.clip(max(lr, rr) if min(lr, rr) == 0 else 0.5 * (lr + rr), 0.0, 1.0))


def hsv_center(sides, x_m, origin_u, origin_v, res, lane_width):
    """HSV 로 찾은 테이프에서 x_m 앞 차선 가운데 y (m). 한쪽만 있으면 차선 폭 절반만큼 안쪽."""
    v = origin_v - x_m / res
    us = [None if s['fit'] is None else float(np.polyval(s['fit'], v)) for s in sides]
    half = lane_width / 2.0 / res
    if us[0] is not None and us[1] is not None and abs(us[1] - us[0]) < 1.2 * half:
        # 커브에서 바깥 테이프 하나만 보이면 왼쪽·오른쪽 창이 같은 테이프를 따라감 -> 테이프 1개로 봄.
        # 차보다 오른쪽(u > 가운데)에 있으면 오른쪽 경계
        u_t = 0.5 * (us[0] + us[1])
        if u_t > origin_u:
            u, how = u_t - half, 'right(same)'
        else:
            u, how = u_t + half, 'left(same)'
    elif us[0] is not None and us[1] is not None:
        u, how = 0.5 * (us[0] + us[1]), 'both'
    elif us[0] is not None:
        u, how = us[0] + half, 'left'
    elif us[1] is not None:
        u, how = us[1] - half, 'right'
    else:
        return None, 'none'
    return (origin_u - u) * res, how


# ---------------- tracker 계산 (tracker_core.hpp 와 같음) ----------------

def pure_pursuit(points, v, t):
    """points: [(x, y)] 후륜축 기준. t: tracker 파라미터 dict. 반환 (조향 rad, 목표점, 곡률) 또는 None."""
    ld = min(max(t['lane.lookahead_k'] * max(v, 0.0) + t['lane.lookahead_l0'], t['lane.lookahead_min']),
             t['lane.lookahead_max'])
    target = None
    for x, y in points:
        d = math.hypot(x, y)
        if d < 1e-3:
            continue
        target = (x, y)
        if d >= ld:
            break
    if target is None:
        return None
    dist = math.hypot(*target)
    curv = 2.0 * math.sin(math.atan2(target[1], target[0])) / dist
    m = t['max_steering_angle']
    return max(-m, min(m, math.atan(t['wheelbase'] * curv))), target, curv


def arc_points(steer, wheelbase, length, step=0.05):
    """후륜축에서 조향 steer 로 length m 갈 때 지나는 바닥 점 (자전거 모델, 실제 축간거리)."""
    k = math.tan(steer) / wheelbase
    pts = []
    for i in range(int(length / step) + 1):
        s = i * step
        if abs(k) < 1e-6:
            pts.append((s, 0.0))
        else:
            pts.append((math.sin(k * s) / k, (1.0 - math.cos(k * s)) / k))
    return pts


def put(img, text, org, scale=0.45, color=(255, 255, 255)):
    (w, h), base = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, scale, 1)
    x, y = org
    x0, y0, x1, y1 = max(x - 2, 0), max(y - h - 3, 0), min(x + w + 2, img.shape[1]), min(y + base + 1, img.shape[0])
    if x1 > x0 and y1 > y0:
        img[y0:y1, x0:x1] = (img[y0:y1, x0:x1] * 0.35).astype(np.uint8)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1, cv2.LINE_AA)


class Collector:
    """ROS 콜백이 넣은 값을 모아 그림·숫자를 만든다 (ROS 없이 시험 가능)."""

    CMDS = ('lane', 'filtered', 'selected', 'drive')

    def __init__(self, args):
        self.args = args
        self.lock = threading.Lock()
        self.bundle = None
        self.bundle_err = None
        self.params = {'lane': dict(DEFAULT_LANE), 'tracker': dict(DEFAULT_TRACKER), 'router': dict(DEFAULT_ROUTER)}
        self.param_src = {'lane': '기본값(노드에서 아직 못 읽음)', 'tracker': '기본값(노드에서 아직 못 읽음)',
                          'router': '기본값(노드에서 아직 못 읽음)'}
        self.cam = None            # (도착 시각, 메시지 또는 꺼낼 함수)
        self.bev_msg = None
        self.plan = None
        self.gap = None
        self.target = None
        self.cmds = {k: None for k in self.CMDS}
        self.odom = None
        self.status = None
        self.times = {k: deque(maxlen=60) for k in ('cam', 'plan', 'bev', 'drive', 'lane')}
        self.cam_jpg = None
        self.bev_jpg = None
        self.vision = {}
        self.history = deque()
        self.buffer = deque()
        self.rec_dir = None
        self.rec_fh = None
        self.last_hist = 0.0
        self.last_img = 0.0
        self.last_rec_img = 0.0
        self.img_seq = 0
        if args.model_dir:
            self.load_bundle(args.model_dir)

    # ---- 입력 ----
    def load_bundle(self, model_dir):
        try:
            b = Bundle(model_dir)
        except Exception as exc:            # noqa: BLE001 - 화면에 이유를 보여 줌
            with self.lock:
                self.bundle_err = f'{model_dir}: {type(exc).__name__}: {exc}'
            return False
        with self.lock:
            self.bundle, self.bundle_err = b, None
        return True

    def on_cam(self, now, getter):
        with self.lock:
            self.cam = (now, getter)
            self.times['cam'].append(now)

    def on_bev(self, now, msg):
        with self.lock:
            self.bev_msg = (now, msg)
            self.times['bev'].append(now)

    def on_plan(self, now, stamp, conf, speed_limit, points):
        with self.lock:
            self.plan = {'t': now, 'stamp': stamp, 'conf': finite(conf, 0.0), 'sl': finite(speed_limit),
                         'pts': [(float(x), float(y)) for x, y in points]}
            self.times['plan'].append(now)

    def on_gap(self, now, conf):
        with self.lock:
            self.gap = {'t': now, 'conf': finite(conf, 0.0)}

    def on_target(self, now, x, y):
        with self.lock:
            self.target = {'t': now, 'x': float(x), 'y': float(y)}

    def on_cmd(self, key, now, speed, steer):
        with self.lock:
            self.cmds[key] = {'t': now, 'v': finite(speed, 0.0), 's': finite(steer, 0.0)}
            if key in ('drive', 'lane'):
                self.times[key].append(now)

    def on_odom(self, now, v):
        with self.lock:
            self.odom = {'t': now, 'v': finite(v, 0.0)}

    def on_status(self, now, text):
        try:
            data = json.loads(text)
        except ValueError:
            return
        with self.lock:
            self.status = {'t': now, **data}

    def set_params(self, group, values):
        with self.lock:
            self.params[group].update({k: v for k, v in values.items() if v is not None})
            self.param_src[group] = '실행 중인 노드'
            want = self.params['lane'].get('model_dir') if group == 'lane' else None
            have = self.bundle.dir if self.bundle else None
        if want and not self.args.model_dir and (have is None or Path(want).expanduser() != Path(have)):
            self.load_bundle(want)

    # ---- 그림 (rate Hz) ----
    def process_images(self, now):
        with self.lock:
            b, cam, bevm = self.bundle, self.cam, self.bev_msg
            plan = dict(self.plan) if self.plan and now - self.plan['t'] < 0.5 else None
            target = dict(self.target) if self.target and now - self.target['t'] < 0.5 else None
            cmds = {k: (dict(v) if v and now - v['t'] < 0.5 else None) for k, v in self.cmds.items()}
            lp, tp = dict(self.params['lane']), dict(self.params['tracker'])
            odom_v = self.odom['v'] if self.odom and now - self.odom['t'] < 0.5 else 0.0
        if b is None:
            return
        cam_img = None
        cam_age = None
        if cam is not None and now - cam[0] < 1.0:
            try:
                msg = cam[1]() if callable(cam[1]) else cam[1]
                cam_img = b.camsim(to_bgr(msg))
                cam_age = now - cam[0]
            except Exception as exc:          # noqa: BLE001
                cam_img = None
                with self.lock:
                    self.vision['cam_err'] = f'{type(exc).__name__}: {exc}'
        bev, bev_src = None, None
        if bevm is not None and now - bevm[0] < 0.5:
            try:
                bev = to_bgr(bevm[1])
                if bev.shape[:2] != (b.bev_h, b.bev_w):
                    bev = None
                else:
                    bev_src = 'lane_planner 디버그 BEV (모델이 본 그대로)'
            except Exception:                 # noqa: BLE001
                bev = None
        if bev is None and cam_img is not None:
            bev, bev_src = b.bev(cam_img), '이 도구가 카메라에서 직접 계산 (lane_planner 디버그 BEV 없음)'

        vis = {'bev_src': bev_src, 'cam_age': rnd(cam_age, 2), 'cam_mean': None}
        sides = None
        if bev is not None:
            mask = lane_mask(bev, lp['hsv_low'], lp['hsv_high'])
            sides = sliding_windows(mask, int(lp['n_windows']), int(lp['window_margin']), int(lp['min_pixels']))
            lr, rr = sides[0]['ratio'], sides[1]['ratio']
            yc, how = hsv_center(sides, 1.0, b.origin_u, b.origin_v, b.res, self.args.lane_width)
            v1 = b.origin_v - 1.0 / b.res
            tape_ys = sorted({round((b.origin_u - float(np.polyval(sd['fit'], v1))) * b.res, 2)
                              for sd in sides if sd['fit'] is not None})
            if len(tape_ys) == 2 and abs(tape_ys[1] - tape_ys[0]) < 0.6 * self.args.lane_width:
                tape_ys = [round(0.5 * (tape_ys[0] + tape_ys[1]), 2)]      # 같은 테이프를 두 번 잡은 것
            vis.update(tape_ys=tape_ys, conf_est=round(confidence(lr, rr), 3), lr=lr, rr=rr, hsv_y=rnd(yc), hsv_how=how,
                       yellow_pct=round(100.0 * float((mask > 0).mean()), 2),
                       win_hits=[[bool(w[4]) for w in s['wins']] for s in sides])
        if cam_img is not None:
            vis['cam_mean'] = round(float(cam_img.mean()), 1)

        pts = plan['pts'] if plan else []
        pp = pure_pursuit(pts, odom_v, tp) if pts else None

        # 카메라 그림
        if cam_img is not None:
            view = cam_img.copy()
            self.draw_camera(view, b, pts, vis, target, pp, cmds)
            ok, buf = cv2.imencode('.jpg', view, [cv2.IMWRITE_JPEG_QUALITY, 70])
            cam_jpg = buf.tobytes() if ok else None
        else:
            cam_jpg = None
        # BEV 그림
        if bev is not None:
            panel = self.draw_bev(bev, b, sides, lp, pts, vis, cmds)
            ok, buf = cv2.imencode('.jpg', panel, [cv2.IMWRITE_JPEG_QUALITY, 80])
            bev_jpg = buf.tobytes() if ok else None
        else:
            bev_jpg = None
        with self.lock:
            self.vision = vis
            if cam_jpg is not None:
                self.cam_jpg = cam_jpg
            if bev_jpg is not None:
                self.bev_jpg = bev_jpg
            if cam_jpg is not None or bev_jpg is not None:
                self.img_seq += 1

    def draw_camera(self, view, b, pts, vis, target, pp, cmds):
        x0 = b.x_near
        x1, (y0, y1) = b.x_range[1], b.y_range
        xs = np.linspace(x0, x1, 40)
        poly = b.ground_to_px([(x, y1) for x in xs] + [(x, y0) for x in xs[::-1]]).astype(np.int32)
        cv2.polylines(view, [poly], True, (0, 200, 0), 1, cv2.LINE_AA)
        fwd = b.ground_to_px([(x, 0.0) for x in np.linspace(x0, 3.0, 12)]).astype(np.int32)
        cv2.polylines(view, [fwd], False, (255, 140, 0), 1, cv2.LINE_AA)
        ring = [(math.cos(a), math.sin(a)) for a in np.linspace(-0.9, 0.9, 40) if math.cos(a) >= x0]
        if len(ring) > 1:
            q = b.ground_to_px(ring).astype(np.int32)
            for i in range(0, len(q) - 1, 2):
                cv2.line(view, tuple(q[i]), tuple(q[i + 1]), (230, 230, 230), 1, cv2.LINE_AA)
        for key, color, width in (('lane', (255, 230, 80), 2), ('drive', (60, 220, 60), 3)):
            c = cmds.get(key)
            if c is None:
                continue
            arc = [p for p in arc_points(c['s'], self.args.wheelbase, 3.0) if p[0] >= x0]
            if len(arc) > 1:
                cv2.polylines(view, [b.ground_to_px(arc).astype(np.int32)], False, color, width, cv2.LINE_AA)
        if vis.get('hsv_y') is not None:
            u, v = b.ground_to_px([(1.0, vis['hsv_y'])])[0].astype(int)
            cv2.drawMarker(view, (int(u), int(v)), (0, 255, 255), cv2.MARKER_TILTED_CROSS, 16, 2, cv2.LINE_AA)
        if pts:
            q = b.ground_to_px(pts).astype(np.int32)
            base = b.ground_to_px([(x0, 0.0)]).astype(np.int32)[0]
            cv2.line(view, tuple(base), tuple(q[0]), (0, 0, 255), 2, cv2.LINE_AA)
            for p in q:
                cv2.circle(view, tuple(p), 6, (0, 0, 255), -1, cv2.LINE_AA)
        if target is not None:
            u, v = b.ground_to_px([(target['x'], target['y'])])[0].astype(int)
            cv2.circle(view, (int(u), int(v)), 9, (255, 0, 255), 2, cv2.LINE_AA)
        txt = []
        if pts:
            txt.append(f'model y {pts[0][1]:+.2f} m')
        if vis.get('hsv_y') is not None:
            txt.append(f'HSV y {vis["hsv_y"]:+.2f} m ({vis["hsv_how"]})')
        if pp is not None:
            txt.append(f'pure pursuit {math.degrees(pp[0]):+.1f} deg')
        put(view, '  |  '.join(txt) if txt else 'no /plan/lane', (6, 18), 0.5, (0, 255, 255))
        put(view, 'red=model  yellow X=HSV center  cyan=camera cmd path  green=/drive path  white=1m',
            (6, view.shape[0] - 8), 0.4)

    def draw_bev(self, bev, b, sides, lp, pts, vis, cmds):
        left = bev.copy()
        mask_img = cv2.cvtColor(lane_mask(bev, lp['hsv_low'], lp['hsv_high']), cv2.COLOR_GRAY2BGR)
        right = (mask_img // 2).astype(np.uint8)
        right[mask_img[:, :, 0] > 0] = (0, 220, 255)
        h = bev.shape[0]
        for img in (left, right):
            uc = int(round(b.origin_u))
            cv2.line(img, (uc, 0), (uc, h), (255, 140, 0), 1)
            v1 = int(round(b.origin_v - 1.0 / b.res))
            for k in range(0, b.bev_w, 8):
                cv2.line(img, (k, v1), (min(k + 4, b.bev_w), v1), (230, 230, 230), 1)
            vn = int(round(b.origin_v - b.x_near / b.res))
            cv2.line(img, (0, vn), (b.bev_w, vn), (90, 90, 90), 1)
            if sides:
                for side in sides:
                    for (u0, v0, u1, v1w, hit) in side['wins']:
                        cv2.rectangle(img, (int(u0), int(v0)), (int(u1), int(v1w) - 1),
                                      (0, 220, 0) if hit else (0, 0, 230), 1)
                    if side['fit'] is not None:
                        vv = np.arange(0, h, 4, dtype=float)
                        uu = np.polyval(side['fit'], vv)
                        cv2.polylines(img, [np.column_stack([uu, vv]).astype(np.int32)], False,
                                      (0, 255, 255), 1, cv2.LINE_AA)
        c = cmds.get('lane')
        if c is not None:
            arc = b.ground_to_bev(arc_points(c['s'], self.args.wheelbase, 3.5)).astype(np.int32)
            cv2.polylines(left, [arc], False, (255, 230, 80), 2, cv2.LINE_AA)
        if vis.get('hsv_y') is not None:
            u, v = b.ground_to_bev([(1.0, vis['hsv_y'])])[0].astype(int)
            cv2.drawMarker(left, (int(u), int(v)), (0, 255, 255), cv2.MARKER_TILTED_CROSS, 12, 2)
        for x, y in pts:
            u, v = b.ground_to_bev([(x, y)])[0].astype(int)
            cv2.circle(left, (int(u), int(v)), 5, (0, 0, 255), -1, cv2.LINE_AA)
        put(left, 'model BEV', (4, 14), 0.42)
        put(left, '1 m', (4, int(round(b.origin_v - 1.0 / b.res)) - 4), 0.4)
        if vis.get('conf_est') is not None:
            put(right, f'conf {vis["conf_est"]:.2f} (L {vis["lr"]:.1f} R {vis["rr"]:.1f})', (4, 14), 0.42,
                (0, 255, 0) if vis['conf_est'] >= self.params['router']['lane_high'] else (0, 200, 255))
            put(right, f'yellow {vis["yellow_pct"]:.1f}%', (4, 30), 0.4)
        put(right, 'HSV mask + windows', (4, h - 6), 0.4)
        return np.hstack([left, np.full((h, 4, 3), 40, np.uint8), right])

    # ---- 숫자 (20 Hz) ----
    def frame(self, now=None):
        now = time.monotonic() if now is None else now
        wall = time.time()
        with self.lock:
            age = lambda d: None if d is None else round(now - d['t'], 2)   # noqa: E731
            rate = lambda q: (round((len(q) - 1) / (q[-1] - q[0]), 1)       # noqa: E731
                              if len(q) > 2 and q[-1] > q[0] and now - q[-1] < 1.0 else 0.0)
            cmds = {k: (None if v is None else {'v': v['v'], 's': v['s'], 'age': age(v)}) for k, v in self.cmds.items()}
            plan = self.plan
            fr = {
                'wall': datetime.now().isoformat(timespec='milliseconds'),
                'hz': {k: rate(q) for k, q in self.times.items()},
                'cmds': cmds,
                'odom_v': None if self.odom is None else self.odom['v'], 'odom_age': age(self.odom),
                'status': None if self.status is None else {k: v for k, v in self.status.items() if k != 't'},
                'status_age': age(self.status),
                'plan': None if plan is None else {
                    'pts': [[round(x, 3), round(y, 3)] for x, y in plan['pts']], 'conf': plan['conf'],
                    'sl': plan['sl'], 'age': age(plan),
                    'delay': None if plan['stamp'] is None else round(wall - plan['stamp'], 3)},
                'gap': None if self.gap is None else {'conf': self.gap['conf'], 'age': age(self.gap)},
                'target': None if self.target is None else {'x': round(self.target['x'], 3),
                                                            'y': round(self.target['y'], 3), 'age': age(self.target)},
                'vision': dict(self.vision),
                'params': {k: dict(v) for k, v in self.params.items()},
                'param_src': dict(self.param_src),
                'bundle': None if self.bundle is None else self.bundle.info(),
                'bundle_err': self.bundle_err,
                'img_seq': self.img_seq,
            }
            odom_v = self.odom['v'] if self.odom else 0.0
            tp = dict(self.params['tracker'])
        fr['diag'] = self.diagnose(fr, odom_v, tp)
        return fr

    def diagnose(self, fr, odom_v, tp):
        """화면용 판단: 순수 추종 조향, 포화·지연, 전환 조건."""
        d = {}
        plan, cm, st = fr['plan'], fr['cmds'], fr['status'] or {}
        rp = fr['params']['router']
        if plan and plan['pts'] and plan['age'] is not None and plan['age'] < 0.5:
            pp = pure_pursuit([tuple(p) for p in plan['pts']], odom_v or 0.0, tp)
            if pp is not None:
                d['pp_deg'] = round(math.degrees(pp[0]), 1)
                raw = math.degrees(math.atan(tp['wheelbase'] * pp[2]))
                d['pp_raw_deg'] = round(raw, 1)
                d['saturated'] = abs(raw) > math.degrees(tp['max_steering_angle']) + 0.05
                d['model_y'] = plan['pts'][0][1]
        lane = cm.get('lane')
        if lane and lane['age'] is not None and lane['age'] < 0.5 and d.get('pp_deg') is not None:
            d['lane_deg'] = round(math.degrees(lane['s']), 1)
            d['lag_deg'] = round(d['pp_deg'] - d['lane_deg'], 1)
        hy = fr['vision'].get('hsv_y')
        if hy is not None and d.get('model_y') is not None:
            d['model_minus_hsv'] = round(d['model_y'] - hy, 3)
        tys = fr['vision'].get('tape_ys') or []
        if tys and d.get('model_y') is not None:
            d['tape_gap'] = round(min(abs(d['model_y'] - t) for t in tys), 3)
        # 전환 조건 (mode_selection.py)
        lc = st.get('lane_confidence')
        gc = st.get('gap_confidence')
        lane_cmd_ok = bool(lane and lane['age'] is not None and lane['age'] < 0.2 and lane['v'] > 0)
        filt = cm.get('filtered')
        filt_ok = bool(filt and filt['age'] is not None and filt['age'] < 0.2 and filt['v'] > 0)
        safety_ok = st.get('safety_state') == 'OK'
        mode = st.get('mode')
        if mode == 'GAP':
            d['to_lane'] = {
                'lane_conf': [lc is not None and lc >= rp['lane_high'], lc],
                'gap_zero': [gc is not None and gc == 0.0, gc],
                'camera_ready': [lane_cmd_ok and filt_ok and safety_ok,
                                 f"카메라 {'O' if lane_cmd_ok else 'X'} / safety 통과 {'O' if filt_ok else 'X'} / "
                                 f"safety {st.get('safety_state')}"],
                'gap_started': [bool(st.get('gap_start_complete')), st.get('gap_start_complete')],
            }
        elif mode == 'LANE':
            d['to_gap'] = {
                'gap_wall': [gc is not None and gc >= 0.5, gc],
                'lane_low': [lc is None or lc < rp['lane_low'], lc],
            }
        return d

    def tick(self):
        now = time.monotonic()
        if now - self.last_img >= 1.0 / self.args.rate:
            self.last_img = now
            self.process_images(now)
        if now - self.last_hist < 0.05:
            return
        self.last_hist = now
        fr = self.frame(now)
        st, d, cm = fr['status'] or {}, fr['diag'], fr['cmds']
        deg = lambda c: None if not c or c['age'] is None or c['age'] > 0.5 else round(math.degrees(c['s']), 1)  # noqa
        h = {'t': round(now, 3), 'my': d.get('model_y'), 'hy': fr['vision'].get('hsv_y'),
             'pp': d.get('pp_deg'), 'lane': deg(cm['lane']), 'drive': deg(cm['drive']),
             'lc': st.get('lane_confidence'), 'ce': fr['vision'].get('conf_est'), 'gc': st.get('gap_confidence'),
             'mode': st.get('selected') or st.get('mode'), 'v': fr['odom_v']}
        with self.lock:
            self.history.append(h)
            while self.history and now - self.history[0]['t'] > 20.0:
                self.history.popleft()
        if now - getattr(self, '_last_buf', 0.0) >= 0.1:
            self._last_buf = now
            rec_img = None
            if now - self.last_rec_img >= self.args.img_every:
                with self.lock:
                    cj, bj = self.cam_jpg, self.bev_jpg
                if cj or bj:
                    self.last_rec_img = now
                    rec_img = (cj, bj)
            entry = {**fr, 'hist': h}
            with self.lock:
                self.buffer.append((entry, rec_img))
                while len(self.buffer) > 600:
                    self.buffer.popleft()
            if self.rec_fh is not None:
                self.write_frame(self.rec_dir, self.rec_fh, entry, rec_img)

    @staticmethod
    def write_frame(folder, fh, entry, rec_img):
        entry = dict(entry)
        if rec_img is not None:
            stamp = datetime.now().strftime('%H%M%S_%f')[:-3]
            for key, data in zip(('cam', 'bev'), rec_img):
                if data:
                    name = f'img/{key}_{stamp}.jpg'
                    (folder / name).write_bytes(data)
                    entry[key + '_jpg'] = name
        fh.write(json.dumps(entry, separators=(',', ':'), ensure_ascii=False) + '\n')

    def start_record(self, folder):
        folder.mkdir(parents=True, exist_ok=True)
        (folder / 'img').mkdir(exist_ok=True)
        self.rec_dir = folder
        self.rec_fh = (folder / 'frames.jsonl').open('w', buffering=1, encoding='utf-8')

    def history_list(self):
        with self.lock:
            return list(self.history)

    def images(self):
        with self.lock:
            return self.cam_jpg, self.bev_jpg

    def save(self):
        out = Path(self.args.save_dir).expanduser() / f'camviz_{datetime.now():%m%d_%H%M%S}'
        out.mkdir(parents=True, exist_ok=True)
        (out / 'img').mkdir()
        with self.lock:
            items = list(self.buffer)
        with (out / 'frames.jsonl').open('w', encoding='utf-8') as fh:
            for entry, rec_img in items:
                self.write_frame(out, fh, entry, rec_img)
        return str(out), len(items)


class Replay:
    """저장 폴더(frames.jsonl + img/) 다시 보기."""

    def __init__(self, folder):
        self.dir = Path(folder).expanduser()
        lines = (self.dir / 'frames.jsonl').read_text(encoding='utf-8').splitlines()
        self.frames = [json.loads(s) for s in lines if s.strip()]
        if not self.frames:
            raise SystemExit(f'빈 기록: {self.dir}')
        last = {'cam': None, 'bev': None}
        self.img_at = []
        for fr in self.frames:
            for k in last:
                if fr.get(k + '_jpg'):
                    last[k] = fr[k + '_jpg']
            self.img_at.append(dict(last))

    def clamp(self, i):
        return max(0, min(int(i), len(self.frames) - 1))

    def frame(self, i):
        i = self.clamp(i)
        fr = dict(self.frames[i])
        fr['img_seq'] = hash((self.img_at[i]['cam'], self.img_at[i]['bev']))
        return fr

    def history_list(self, i):
        i = self.clamp(i)
        out = []
        for k in range(max(0, i - 200), i + 1):
            h = dict(self.frames[k].get('hist') or {})
            h['t'] = k * 0.1
            out.append(h)
        return out

    def image(self, i, key):
        name = self.img_at[self.clamp(i)][key]
        if not name:
            return None
        p = self.dir / name
        return p.read_bytes() if p.is_file() else None


def make_handler(source, args):
    page = (HERE / 'c2_camviz.html').read_text(encoding='utf-8')
    replay = isinstance(source, Replay)

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_):
            pass

        def send(self, body, ctype='application/json'):
            data = body.encode('utf-8') if isinstance(body, str) else body
            self.send_response(200)
            self.send_header('Content-Type', ctype + ('; charset=utf-8' if ctype.startswith(('text', 'application'))
                                                      else ''))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            url = urlparse(self.path)
            q = parse_qs(url.query)
            i = int(q.get('i', ['0'])[0]) if replay else 0
            try:
                if url.path == '/':
                    self.send(page, 'text/html')
                elif url.path == '/meta':
                    self.send(json.dumps({'replay': replay, 'n': len(source.frames) if replay else None,
                                          'wheelbase': args.wheelbase}))
                elif url.path == '/state':
                    fr = source.frame(i) if replay else source.frame()
                    self.send(json.dumps(fr, separators=(',', ':'), ensure_ascii=False))
                elif url.path == '/hist':
                    self.send(json.dumps(source.history_list(i) if replay else source.history_list(),
                                         separators=(',', ':')))
                elif url.path in ('/cam.jpg', '/bev.jpg'):
                    key = url.path[1:4]
                    if replay:
                        data = source.image(i, key)
                    else:
                        cam, bev = source.images()
                        data = cam if key == 'cam' else bev
                    if data:
                        self.send(data, 'image/jpeg')
                    else:
                        self.send_response(204)
                        self.end_headers()
                elif url.path == '/save' and not replay:
                    path, n = source.save()
                    self.send(json.dumps({'path': path, 'frames': n}, ensure_ascii=False))
                elif url.path == '/favicon.ico':
                    self.send_response(204)
                    self.end_headers()
                else:
                    self.send_response(404)
                    self.end_headers()
            except (BrokenPipeError, ConnectionResetError):
                pass

    return Handler


def run_ros(collector, args):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Image
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    from geometry_msgs.msg import PointStamped
    from ackermann_msgs.msg import AckermannDriveStamped
    from rcl_interfaces.srv import GetParameters
    try:
        from race_msgs.msg import LocalPlan
    except ImportError as exc:
        raise SystemExit('race_msgs 없음: source ~/skeleton/install/setup.bash 후 다시 (c2_camviz.sh 가 해 줌)') from exc

    class Viz(Node):
        def __init__(self):
            super().__init__('c2_camviz')
            mono = time.monotonic
            # 카메라는 직렬화된 채로 받아 두고, 그릴 때(초당 rate 번)만 풀어서 Jetson 부담을 줄임
            try:
                self.create_subscription(Image, args.image_topic,
                                         lambda raw: collector.on_cam(mono(), lambda r=raw: deserialize_message(r, Image)),
                                         qos_profile_sensor_data, raw=True)
            except TypeError:                 # raw 구독을 못 쓰는 rclpy: 보통 구독 (부담 조금 큼)
                self.create_subscription(Image, args.image_topic, lambda m: collector.on_cam(mono(), m),
                                         qos_profile_sensor_data)
            self.create_subscription(Image, '/lane/debug_bev', lambda m: collector.on_bev(mono(), m), 2)
            self.create_subscription(LocalPlan, '/plan/lane', lambda m: collector.on_plan(
                mono(), m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.confidence, m.speed_limit,
                [(p.x, p.y) for p in m.points]), 10)
            self.create_subscription(LocalPlan, '/plan/gap', lambda m: collector.on_gap(mono(), m.confidence), 10)
            self.create_subscription(PointStamped, '/tracker/target',
                                     lambda m: collector.on_target(mono(), m.point.x, m.point.y), 10)
            for key, topic in (('lane', '/c2_transition/camera_cmd'), ('filtered', '/c2_transition/lane_filtered_cmd'),
                               ('selected', '/c2_transition/selected_cmd'), ('drive', '/drive')):
                self.create_subscription(AckermannDriveStamped, topic, lambda m, k=key: collector.on_cmd(
                    k, mono(), m.drive.speed, m.drive.steering_angle), qos_profile_sensor_data)
            self.create_subscription(Odometry, '/odom', lambda m: collector.on_odom(mono(), m.twist.twist.linear.x),
                                     qos_profile_sensor_data)
            self.create_subscription(String, '/c2_transition/status', lambda m: collector.on_status(mono(), m.data), 10)
            self.create_timer(0.02, collector.tick)
            self.targets = {
                'lane': ('lane_planner', ['model_dir', 'hsv_low', 'hsv_high', 'n_windows', 'window_margin',
                                          'min_pixels', 'speed_limit']),
                'tracker': ('tracker', ['wheelbase', 'max_steering_angle', 'max_steering_rate', 'a_lat_max',
                                        'lane.lookahead_k', 'lane.lookahead_l0', 'lane.lookahead_min',
                                        'lane.lookahead_max', 'lane.v_max']),
                'router': ('c2_command_router', ['requested_mode', 'lane_high', 'lane_low', 'confirm_frames']),
            }
            self.clients_ = {}
            self.pending = {}
            self.create_timer(3.0, self.read_params)

        def read_params(self):
            nodes = self.get_node_names_and_namespaces()
            for key, (name, names) in self.targets.items():
                if self.pending.get(key) is not None and not self.pending[key].done():
                    continue
                match = [(n, ns) for n, ns in nodes if n == name]
                if not match:
                    continue
                n, ns = match[0]
                full = (ns.rstrip('/') + '/' + n) if ns not in ('', '/') else '/' + n
                cl = self.clients_.get(full)
                if cl is None:
                    cl = self.clients_[full] = self.create_client(GetParameters, full + '/get_parameters')
                if not cl.service_is_ready():
                    continue
                req = GetParameters.Request()
                req.names = names
                fut = cl.call_async(req)
                self.pending[key] = fut
                fut.add_done_callback(lambda f, k=key, ns_=names: self.on_params(k, ns_, f))

        def on_params(self, key, names, fut):
            try:
                values = fut.result().values
            except Exception:                 # noqa: BLE001
                return
            out = {}
            for name, v in zip(names, values):
                if v.type == 1:
                    out[name] = bool(v.bool_value)
                elif v.type == 2:
                    out[name] = int(v.integer_value)
                elif v.type == 3:
                    out[name] = float(v.double_value)
                elif v.type == 4:
                    out[name] = v.string_value
                elif v.type == 7:
                    out[name] = [int(x) for x in v.integer_array_value]
                elif v.type == 8:
                    out[name] = [float(x) for x in v.double_array_value]
            if out:
                collector.set_params(key, out)

    rclpy.init()
    node = Viz()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', type=int, default=8091)
    ap.add_argument('--model-dir', default='', help='비우면 실행 중인 lane_planner 의 model_dir 을 읽어서 씀')
    ap.add_argument('--image-topic', default='/flir_camera/image_raw')
    ap.add_argument('--rate', type=float, default=5.0, help='그림 갱신 Hz (Jetson 부담을 줄이려면 낮춤)')
    ap.add_argument('--wheelbase', type=float, default=0.33, help='실제 축간거리: 예상 경로 그림용')
    ap.add_argument('--lane-width', type=float, default=1.2, help='테이프 중심 간격 (한쪽만 보일 때 가운데 계산)')
    ap.add_argument('--img-every', type=float, default=0.5, help='기록에 그림 저장 간격 (초)')
    ap.add_argument('--no-record', action='store_true', help='~/c2_camviz_rec/ 자동 저장 끄기')
    ap.add_argument('--save-dir', default='~/c2_camviz_saves')
    ap.add_argument('--replay', help='저장 폴더 다시 보기 (ROS 불필요)')
    args = ap.parse_args()

    if args.replay:
        source = Replay(args.replay)
        print(f'다시 보기: {source.dir} ({len(source.frames)} 프레임) -> http://localhost:{args.port}')
        ThreadingHTTPServer(('0.0.0.0', args.port), make_handler(source, args)).serve_forever()
        return

    collector = Collector(args)
    if not args.no_record:
        folder = Path('~/c2_camviz_rec').expanduser() / datetime.now().strftime('%m%d_%H%M%S')
        collector.start_record(folder)
        print(f'기록: {folder}  (그림 {args.img_every}s 마다, 숫자 0.1s 마다)')
    server = ThreadingHTTPServer(('0.0.0.0', args.port), make_handler(collector, args))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print(f'브라우저: http://<Jetson IP>:{args.port}   종료: Ctrl+C')
    print('model_dir·HSV·tracker·전환 기준은 실행 중인 노드에서 3초마다 읽음 (주행을 띄우기 전이면 기본값)')
    try:
        run_ros(collector, args)
    finally:
        server.shutdown()
        if collector.rec_fh is not None:
            collector.rec_fh.close()
            print(f'기록 저장: {collector.rec_dir}')


if __name__ == '__main__':
    main()
