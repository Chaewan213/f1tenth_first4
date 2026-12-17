#!/usr/bin/env python3
"""c2_camviz 자체 시험 (ROS 불필요): python3 test_c2_camviz.py [팀 lane_core.py 경로]

1. 가짜 car_model 묶음(카메라 높이 0.269 m, 후륜축->카메라 0.273 m, pitch 14.2°)을 만들고
   H_i2g 에서 카메라 자세를 되찾는지
2. 직선·왼쪽 커브·오른쪽 테이프만 보이는 장면을 그려서
   - 신뢰도 계산이 팀 lane_core.lane_visibility 와 완전히 같은지 (경로를 주면)
   - 테이프로 잰 1 m 앞 가운데 y 가 정답(직선 0, 반지름 2 m 왼쪽 커브 +0.27)에 가까운지
3. 순수 추종 조향이 tracker_core.hpp 식과 같은지
4. Collector 가 메시지를 받아 그림·JSON 을 만들고, 기록·다시 보기가 되는지
"""
import importlib.util
import json
import math
import sys
import tempfile
import time
import types
from pathlib import Path

import cv2
import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
import c2_camviz as cv  # noqa: E402

SRC = (1920, 1200)
CAM = (640, 400)


def make_bundle(folder, height=0.269, x_cam=0.273, pitch_deg=14.2):
    folder.mkdir(parents=True, exist_ok=True)
    fx = 1100.0
    K = np.array([[fx, 0, SRC[0] / 2], [0, fx, SRC[1] / 2], [0, 0, 1.0]])
    Kc = np.diag([CAM[0] / SRC[0], CAM[1] / SRC[1], 1.0]) @ K
    th = math.radians(pitch_deg)
    # 차량 (x 앞, y 왼, z 위) -> 카메라 (x 오른, y 아래, z 앞), pitch 만큼 아래를 봄
    R_vc = cv._R_VC
    Rp = np.array([[1, 0, 0], [0, math.cos(th), -math.sin(th)], [0, math.sin(th), math.cos(th)]])
    R = Rp @ R_vc
    C = np.array([x_cam, 0.0, height])
    t = -R @ C
    H_g2i = Kc @ np.column_stack([R[:, 0], R[:, 1], t])
    H_i2g = np.linalg.inv(H_g2i)
    np.save(folder / 'H_i2g.npy', H_i2g)
    (folder / 'model.onnx').write_bytes(b'fake model')
    import hashlib
    cfg = {'camera': {'image_width': CAM[0], 'image_height': CAM[1]},
           'bev': {'resolution_m': 0.01, 'x_range_m': [0.2, 4.0], 'y_range_m': [-1.5, 1.5]},
           'lane': {'color_floor': [60, 60, 60]}, 'model': {'arch': 'resnet18'}, 'waypoints': {'norm_m': 1.0}}
    man = {'file': 'model.onnx', 'sha256': hashlib.sha256(b'fake model').hexdigest(), 'config': cfg,
           'created_utc': '2026-12-08T00:00:00Z'}
    (folder / 'checkpoint.json').write_text(json.dumps(man))
    ost = {'image_width': SRC[0], 'image_height': SRC[1],
           'camera_matrix': {'rows': 3, 'cols': 3, 'data': K.flatten().tolist()},
           'distortion_coefficients': {'rows': 1, 'cols': 5, 'data': [0.0] * 5}}
    (folder / 'ost.yaml').write_text(yaml.safe_dump(ost))
    return H_i2g, Kc


def render(H_i2g, scene):
    """카메라 640x400 영상을 그린 뒤 원본 크기로 키움. scene(x, y) -> True 면 노란 테이프."""
    u, v = np.meshgrid(np.arange(CAM[0]) + 0.5, np.arange(CAM[1]) + 0.5)
    p = np.stack([u.ravel(), v.ravel(), np.ones(u.size)])
    g = H_i2g @ p
    with np.errstate(divide='ignore', invalid='ignore'):
        x, y = g[0] / g[2], g[1] / g[2]
    ground = (g[2] > 0) & (x > 0)
    img = np.full((CAM[1] * CAM[0], 3), (40, 40, 40), np.uint8)
    img[ground] = (90, 90, 90)
    tape = ground & scene(np.where(ground, x, 0), np.where(ground, y, 0))
    img[tape] = (0, 200, 230)            # BGR 노랑 (H 약 27)
    img = img.reshape(CAM[1], CAM[0], 3)
    return cv2.resize(img, SRC, interpolation=cv2.INTER_NEAREST)


def straight(x, y):
    return (np.abs(y - 0.6) < 0.025) | (np.abs(y + 0.6) < 0.025)


def left_curve(x, y, R=2.0):
    r = np.hypot(x, y - R)               # 가운데선 = (0, R) 중심 반지름 R 원
    return (np.abs(r - (R - 0.6)) < 0.025) | (np.abs(r - (R + 0.6)) < 0.025)


def right_only(x, y):
    return np.abs(y + 0.6) < 0.025


def img_msg(bgr):
    return types.SimpleNamespace(encoding='bgr8', height=bgr.shape[0], width=bgr.shape[1],
                                 step=bgr.shape[1] * 3, data=bgr.tobytes())


def check(name, ok, detail=''):
    print(('PASS ' if ok else 'FAIL ') + name + (f'  {detail}' if detail else ''))
    if not ok:
        check.failed += 1


check.failed = 0


def main():
    ref = None
    if len(sys.argv) > 1:
        spec = importlib.util.spec_from_file_location('lane_core_ref', sys.argv[1])
        ref = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(ref)
    tmp = Path(tempfile.mkdtemp())
    H, Kc = make_bundle(tmp / 'car_model')
    b = cv.Bundle(tmp / 'car_model')
    h, x, p = b.pose
    check('카메라 자세 되찾기', abs(h - 0.269) < 1e-6 and abs(x - 0.273) < 1e-6 and abs(p - 14.2) < 1e-6,
          f'높이 {h:.4f} x {x:.4f} pitch {p:.3f}')
    check('BEV 크기', (b.bev_w, b.bev_h) == (300, 380))

    lp = cv.DEFAULT_LANE
    for name, scene, want_y, want_how in (('직선', straight, 0.0, 'both'),
                                         ('왼쪽 커브 R2', left_curve, 2.0 - math.sqrt(3.0), 'right(same)'),
                                         ('오른쪽 테이프만', right_only, 0.0, 'right')):
        cam = b.camsim(cv.to_bgr(img_msg(render(H, scene))))
        bev = b.bev(cam)
        mask = cv.lane_mask(bev, lp['hsv_low'], lp['hsv_high'])
        sides = cv.sliding_windows(mask, lp['n_windows'], lp['window_margin'], lp['min_pixels'])
        conf = cv.confidence(sides[0]['ratio'], sides[1]['ratio'])
        if ref is not None:
            P = ref.LaneParams(bev_width=b.bev_w, bev_height=b.bev_h, m_per_px=b.res, origin_u=b.origin_u,
                               origin_v=b.origin_v, hsv_low=tuple(lp['hsv_low']), hsv_high=tuple(lp['hsv_high']),
                               n_windows=lp['n_windows'], window_margin=lp['window_margin'],
                               min_pixels=lp['min_pixels'])
            rc = ref.lane_visibility(bev, P)
            lf, rf, lr, rr = ref.sliding_window_fit(ref.lane_mask(bev, P), P)
            same_fit = all((a is None and c['fit'] is None) or (a is not None and c['fit'] is not None
                                                                and np.allclose(a, c['fit']))
                           for a, c in zip((lf, rf), sides))
            check(f'{name}: 신뢰도 = 팀 lane_core', rc == conf and same_fit, f'{conf:.3f} vs {rc:.3f}')
        yc, how = cv.hsv_center(sides, 1.0, b.origin_u, b.origin_v, b.res, 1.2)
        check(f'{name}: 테이프 가운데 y', yc is not None and abs(yc - want_y) < (0.1 if 'same' in want_how else 0.05) and how == want_how,
              f'{yc if yc is None else round(yc, 3)} (정답 {want_y:+.3f}, {how}), 창 '
              + ' '.join(''.join('■' if w[4] else '□' for w in s['wins']) for s in sides) + f', 신뢰도 {conf:.2f}')

    # 순수 추종 = tracker_core.hpp
    t = dict(cv.DEFAULT_TRACKER)
    res = cv.pure_pursuit([(1.0, 0.3)], 1.4, t)
    want = math.atan(0.33 * 2 * math.sin(math.atan2(0.3, 1.0)) / math.hypot(1.0, 0.3))
    check('순수 추종 식', abs(res[0] - want) < 1e-12, f'{math.degrees(res[0]):.2f}°')
    t2 = {**t, 'wheelbase': 0.28}
    check('wheelbase 0.28 이면 조향 약해짐', abs(cv.pure_pursuit([(1.0, 0.3)], 1.4, t2)[0]) < abs(res[0]))
    sat = cv.pure_pursuit([(0.5, 0.5)], 0.5, t)
    check('조향 한계 적용', abs(sat[0] - t['max_steering_angle']) < 1e-12)
    arc = cv.arc_points(0.2, 0.33, 2.0)
    k = math.tan(0.2) / 0.33
    check('예상 경로 원호', all(abs(math.hypot(px, py - 1 / k) - 1 / k) < 1e-9 for px, py in arc))

    # Collector 끝까지
    args = types.SimpleNamespace(model_dir=str(tmp / 'car_model'), rate=100.0, wheelbase=0.33, lane_width=1.2,
                                 img_every=0.0, save_dir=str(tmp / 'saves'))
    col = cv.Collector(args)
    col.start_record(tmp / 'rec')
    frame_cam = render(H, left_curve)
    for i in range(30):
        now = time.monotonic()
        col.on_cam(now, lambda: img_msg(frame_cam))
        col.on_plan(now, time.time() - 0.08, 0.62, 1.4, [(1.0, 0.0)])
        col.on_target(now, 1.0, 0.0)
        col.on_cmd('lane', now, 1.4, 0.05)
        col.on_cmd('filtered', now, 1.4, 0.05)
        col.on_cmd('drive', now, 1.4, 0.05)
        col.on_odom(now, 1.3)
        col.on_status(now, json.dumps({'mode': 'LANE', 'selected': 'LANE', 'reason': 'forwarded_camera_through_aeb',
                                       'lane_confidence': 0.62, 'gap_confidence': 0.0, 'safety_state': 'OK',
                                       'gap_start_complete': True}))
        col.tick()
        time.sleep(0.02)
    fr = col.frame()
    json.dumps(fr)
    cam_jpg, bev_jpg = col.images()
    check('그림 생성', cam_jpg is not None and bev_jpg is not None)
    d = fr['diag']
    check('진단: 모델이 테이프 가운데보다 오른쪽', d.get('model_minus_hsv', 0) < -0.1, json.dumps(d, ensure_ascii=False))
    check('진단: LANE 이면 GAP 전환 조건 표시', 'to_gap' in d)
    check('지연 계산', abs(fr['plan']['delay'] - 0.08) < 0.06, str(fr['plan']['delay']))
    col.rec_fh.close()
    rp = cv.Replay(tmp / 'rec')
    check('다시 보기', len(rp.frames) > 3 and rp.image(len(rp.frames) - 1, 'cam') is not None, f'{len(rp.frames)} 프레임')
    path, n = col.save()
    check('저장 버튼', n > 3 and (Path(path) / 'frames.jsonl').is_file(), path)
    for name, data in (('cam', cam_jpg), ('bev', bev_jpg)):
        (tmp / f'{name}.jpg').write_bytes(data)
    print('그림:', tmp / 'cam.jpg', tmp / 'bev.jpg')
    print('결과:', '모두 통과' if check.failed == 0 else f'{check.failed}개 실패')
    return 1 if check.failed else 0


if __name__ == '__main__':
    sys.exit(main())
