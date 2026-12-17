#!/usr/bin/env python3
"""c2 주행 실시간 보기 — 라이다 스캔, v4 판단, 카메라/최종 명령, 모드 전환을 브라우저로.

차량에 아무 명령도 내지 않는다 (구독만).

Jetson (어떤 주행 코드든 띄운 상태에서, 새 창):
    bash ~/c2_viz/c2_viz.sh                  # http://<Jetson IP>:8090, ~/c2_viz_rec/ 에 자동 저장
차체 치수·조향 한계는 실행 중인 v4 노드에서, 측면 벽 기준은 gap_planner 노드에서 직접 읽는다.
Mac (ROS 없이 저장본 다시 보기):
    python3 c2_viz.py --replay <파일.jsonl>    # http://localhost:8090

화면
  위에서 본 그림: 점 = 라이다(가까울수록 빨강), 회색 상자 = 차체(v4 치수),
    주황 = v4 명령 조향으로 갈 길(1.5 s), 파랑 = 카메라(차선) 명령, 초록 굵은 선 = 실제 /drive,
    주황 점선 = v4 목표 방향(tgt), 양옆 부채꼴 = 전환 판단용 측면 창(60~90°)과 벽 기준 거리
  오른쪽: 모드·선택·멈춘 이유, v4 상태(FAST/BRAKE/AVOID/STOP·HUG 등)와 범퍼·통로·양옆 거리,
    각 명령의 속도·조향, 실제 속도(/odom), 차선 신뢰도·GAP 점수, safety 상태, 토픽 주기
  아래: 최근 20 s 조향(도)·속도 그래프, 모드 띠
  버튼: 멈춤(화면만), 최근 60 s 저장(~/c2_viz_saves/), 확대/축소
"""
import argparse
import json
import math
import os
import re
import threading
import time
from collections import deque
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

HERE = Path(__file__).resolve().parent
V4_LINE = re.compile(
    r'^\[(\w+)\s*([^\]]*)\]\s*bmp=([-\d.]+)m\s+corr=([-\d.]+)m\s*\|\s*side=\(([-\d.]+),([-\d.]+)\)\s*\|\s*'
    r'tgt=\s*([-+\d.]+)\s+st=\s*([-+\d.]+)\s*\|\s*erpm=(-?\d+)')


def finite(x, default=None):
    try:
        x = float(x)
    except (TypeError, ValueError):
        return default
    return x if math.isfinite(x) else default


def v4_geometry(path, params_yaml=None):
    """v4 치수·조향 한계 (차체 그림용): v4 파일 기본값 → 튜닝 yaml 값으로 덮어씀."""
    geo = {'car_width': 0.29, 'lidar_to_front': 0.16, 'lidar_to_rear': 0.413, 'max_steer_rad': 0.36}
    try:
        text = Path(path).expanduser().read_text()
        for key in geo:
            m = re.search(rf'"{key}":\s*([-\d.]+)', text)
            if m:
                geo[key] = float(m.group(1))
    except OSError:
        pass
    if params_yaml and params_yaml != 'none':
        try:
            for line in Path(params_yaml).expanduser().read_text().splitlines():
                m = re.match(r'\s*(\w+):\s*([-\d.]+)\s*$', line)
                if m and m.group(1) in geo:
                    geo[m.group(1)] = float(m.group(2))
        except OSError:
            pass
    return geo


class Collector:
    """ROS 콜백이 넣은 값을 모아 화면용 프레임을 만든다 (ROS 없이 시험 가능)."""

    CMDS = ('v4', 'lane', 'selected', 'drive')

    def __init__(self, args):
        self.args = args
        self.lock = threading.Lock()
        self.geo = dict(args.geo)
        self.corridor = args.corridor
        self.param_src = {'v4': '기본값(노드에서 아직 못 읽음)', 'gap': '기본값(노드에서 아직 못 읽음)'}
        self.scan = None
        self.scan_times = deque(maxlen=40)
        self.drive_times = deque(maxlen=80)
        self.cmds = {k: None for k in self.CMDS}
        self.odom = None
        self.status = None
        self.safety = None
        self.plans = {'lane': None, 'gap': None}
        self.v4log = None
        self.history = deque()
        self.buffer = deque()           # 저장용 최근 프레임 (60 s)
        self.record = None
        self.last_hist = 0.0
        self.last_buf = 0.0

    # ---- 입력 ----
    def on_scan(self, now, angle_min, angle_inc, ranges):
        r = [int(round(v * 100)) if (v is not None and math.isfinite(v) and v > 0.0) else 0 for v in ranges]
        with self.lock:
            self.scan = {'t': now, 'amin': angle_min, 'ainc': angle_inc, 'r': r}
            self.scan_times.append(now)

    def on_cmd(self, key, now, speed, steer):
        with self.lock:
            self.cmds[key] = {'t': now, 'v': finite(speed, 0.0), 's': finite(steer, 0.0)}
            if key == 'drive':
                self.drive_times.append(now)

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

    def on_safety(self, now, text):
        with self.lock:
            self.safety = {'t': now, 'text': str(text)[:120]}

    def on_plan(self, key, now, conf, points):
        with self.lock:
            self.plans[key] = {'t': now, 'conf': finite(conf, 0.0),
                               'pts': [[round(x, 3), round(y, 3)] for x, y in points[:20]]}

    def on_rosout(self, now, name, msg):
        if 'fast_disparity' not in name:
            return
        m = V4_LINE.match(msg.strip())
        if not m:
            return
        st, tags, bmp, corr, ls, rs, tgt, steer, erpm = m.groups()
        with self.lock:
            self.v4log = {'t': now, 'state': st, 'tags': tags.strip(), 'bmp': float(bmp),
                          'corr': float(corr), 'left': float(ls), 'right': float(rs),
                          'tgt': float(tgt), 'st': float(steer), 'erpm': int(erpm)}

    def set_params(self, source, values):
        """실행 중인 노드에서 읽은 파라미터 반영."""
        with self.lock:
            if source == 'v4':
                for k in ('car_width', 'lidar_to_front', 'lidar_to_rear', 'max_steer_rad'):
                    if values.get(k) is not None:
                        self.geo[k] = float(values[k])
                self.param_src['v4'] = '실행 중인 v4 노드'
            elif source == 'gap' and values.get('corridor_side_max') is not None:
                self.corridor = float(values['corridor_side_max'])
                self.param_src['gap'] = '실행 중인 gap_planner 노드'

    # ---- 계산 ----
    def derived(self, scan):
        """정면 범퍼 거리, 측면 창(60~90°) 최소 거리, GAP 점수(팀 gap_planner 방식)."""
        with self.lock:
            g, c = dict(self.geo), self.corridor
        out = {'front': None, 'left': None, 'right': None}
        if not scan:
            return out
        half = g['car_width'] / 2.0
        front = left = right = None
        lo, hi = math.radians(60.0), math.radians(90.0)
        for i, rc in enumerate(scan['r']):
            if rc <= 0:
                continue
            r = rc / 100.0
            a = scan['amin'] + i * scan['ainc']
            a = math.atan2(math.sin(a), math.cos(a))
            x, y = r * math.cos(a), r * math.sin(a)
            if x > g['lidar_to_front'] and abs(y) <= half:
                d = x - g['lidar_to_front']
                front = d if front is None else min(front, d)
            if lo <= a <= hi:
                left = r if left is None else min(left, r)
            if -hi <= a <= -lo:
                right = r if right is None else min(right, r)
        out.update(front=front, left=left, right=right)
        out['gap_score_est'] = 0.5 * (left is not None and left < c) + 0.5 * (right is not None and right < c)
        return out

    def frame(self, now=None):
        now = time.monotonic() if now is None else now
        with self.lock:
            age = lambda d: None if d is None else round(now - d['t'], 2)
            rate = lambda q: round((len(q) - 1) / (q[-1] - q[0]), 1) if len(q) > 2 and q[-1] > q[0] else 0.0
            cmds = {k: (None if v is None else {**{kk: vv for kk, vv in v.items() if kk != 't'}, 'age': age(v)})
                    for k, v in self.cmds.items()}
            fr = {
                'wall': datetime.now().isoformat(timespec='milliseconds'),
                'scan': None if self.scan is None else {k: v for k, v in self.scan.items() if k != 't'},
                'scan_age': age(self.scan), 'scan_hz': rate(self.scan_times), 'drive_hz': rate(self.drive_times),
                'cmds': cmds,
                'odom_v': None if self.odom is None else self.odom['v'], 'odom_age': age(self.odom),
                'status': None if self.status is None else {k: v for k, v in self.status.items() if k != 't'},
                'status_age': age(self.status),
                'safety': None if self.safety is None else self.safety['text'], 'safety_age': age(self.safety),
                'plans': {k: (None if v is None else {**{kk: vv for kk, vv in v.items() if kk != 't'}, 'age': age(v)})
                          for k, v in self.plans.items()},
                'v4': None if self.v4log is None else {**{k: v for k, v in self.v4log.items() if k != 't'},
                                                       'age': age(self.v4log)},
                'geo': dict(self.geo), 'corridor': self.corridor, 'param_src': dict(self.param_src),
            }
            scan = self.scan
        fr['derived'] = self.derived(scan)
        return fr

    def tick(self):
        """주기적으로 그래프 기록·저장 버퍼·연속 기록."""
        now = time.monotonic()
        if now - self.last_hist < 0.05:
            return
        self.last_hist = now
        fr = self.frame(now)
        st = fr['status'] or {}
        c = fr['cmds']
        deg = lambda d: None if d is None else round(math.degrees(d['s']), 1)
        h = {'t': round(now, 3), 'v4': deg(c['v4']), 'lane': deg(c['lane']), 'drive': deg(c['drive']),
             'dv': None if c['drive'] is None else c['drive']['v'], 'ov': fr['odom_v'],
             'mode': st.get('selected') or st.get('mode'), 'lc': st.get('lane_confidence'),
             'gc': st.get('gap_confidence'), 'v4s': (fr['v4'] or {}).get('state')}
        with self.lock:
            self.history.append(h)
            while self.history and now - self.history[0]['t'] > 20.0:
                self.history.popleft()
        if now - self.last_buf >= 0.1:            # 저장·기록은 10 Hz
            self.last_buf = now
            with self.lock:
                self.buffer.append(fr)
                while len(self.buffer) > 600:
                    self.buffer.popleft()
            if self.record is not None:
                self.record.write(json.dumps(fr, separators=(',', ':')) + '\n')

    def history_list(self):
        with self.lock:
            return list(self.history)

    def save(self):
        out_dir = Path(self.args.save_dir).expanduser()
        out_dir.mkdir(parents=True, exist_ok=True)
        path = out_dir / f'c2viz_{datetime.now():%m%d_%H%M%S}.jsonl'
        with self.lock:
            frames = list(self.buffer)
        with path.open('w') as fh:
            for fr in frames:
                fh.write(json.dumps(fr, separators=(',', ':')) + '\n')
        return str(path), len(frames)


class Replay:
    def __init__(self, path, args):
        self.frames = [json.loads(line) for line in Path(path).read_text().splitlines() if line.strip()]
        if not self.frames:
            raise SystemExit(f'빈 파일: {path}')
        self.args = args

    def frame(self, i):
        return self.frames[max(0, min(int(i), len(self.frames) - 1))]

    def history_list(self, i):
        i = max(0, min(int(i), len(self.frames) - 1))
        out = []
        for k in range(max(0, i - 200), i + 1):        # 10 Hz × 20 s
            fr = self.frames[k]
            st = fr.get('status') or {}
            c = fr.get('cmds') or {}
            deg = lambda d: None if not d else round(math.degrees(d['s']), 1)
            out.append({'t': k * 0.1, 'v4': deg(c.get('v4')), 'lane': deg(c.get('lane')),
                        'drive': deg(c.get('drive')), 'dv': (c.get('drive') or {}).get('v'),
                        'ov': fr.get('odom_v'), 'mode': st.get('selected') or st.get('mode'),
                        'lc': st.get('lane_confidence'), 'gc': st.get('gap_confidence'),
                        'v4s': (fr.get('v4') or {}).get('state')})
        return out


def make_handler(source, args):
    page = (HERE / 'c2_viz.html').read_text(encoding='utf-8')
    replay = isinstance(source, Replay)

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_):
            pass

        def send(self, body, ctype='application/json'):
            data = body.encode('utf-8') if isinstance(body, str) else body
            self.send_response(200)
            self.send_header('Content-Type', ctype + '; charset=utf-8')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            url = urlparse(self.path)
            q = parse_qs(url.query)
            i = int(q.get('i', ['0'])[0]) if replay else 0
            if url.path == '/':
                self.send(page, 'text/html')
            elif url.path == '/meta':
                self.send(json.dumps({'replay': replay, 'n': len(source.frames) if replay else None,
                                      'geo': args.geo, 'corridor': args.corridor,
                                      'axle_from_lidar': args.axle, 'wheelbase': args.wheelbase}))
            elif url.path == '/state':
                fr = source.frame(i) if replay else source.frame()
                self.send(json.dumps(fr, separators=(',', ':')))
            elif url.path == '/hist':
                self.send(json.dumps(source.history_list(i) if replay else source.history_list(),
                                     separators=(',', ':')))
            elif url.path == '/favicon.ico':
                self.send_response(204)
                self.end_headers()
            elif url.path == '/save' and not replay:
                path, n = source.save()
                self.send(json.dumps({'path': path, 'frames': n}))
            else:
                self.send_response(404)
                self.end_headers()

    return Handler


def run_ros(collector, args):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    from ackermann_msgs.msg import AckermannDriveStamped
    from rcl_interfaces.msg import Log
    from rcl_interfaces.srv import GetParameters
    try:
        from race_msgs.msg import LocalPlan
    except ImportError:
        LocalPlan = None

    class Viz(Node):
        def __init__(self):
            super().__init__('c2_viz')
            mono = time.monotonic
            self.create_subscription(LaserScan, args.scan, lambda m: collector.on_scan(
                mono(), m.angle_min, m.angle_increment, list(m.ranges)), qos_profile_sensor_data)
            self.create_subscription(Odometry, '/odom', lambda m: collector.on_odom(
                mono(), m.twist.twist.linear.x), qos_profile_sensor_data)
            for key, topic in (('v4', '/c2_transition/lidar_cmd'), ('lane', '/c2_transition/camera_cmd'),
                               ('selected', '/c2_transition/selected_cmd'), ('drive', '/drive')):
                self.create_subscription(AckermannDriveStamped, topic,
                                         lambda m, k=key: collector.on_cmd(k, mono(), m.drive.speed,
                                                                           m.drive.steering_angle), 10)
            self.create_subscription(String, '/c2_transition/status',
                                     lambda m: collector.on_status(mono(), m.data), 10)
            self.create_subscription(String, '/safety/status', lambda m: collector.on_safety(mono(), m.data), 10)
            self.create_subscription(Log, '/rosout', lambda m: collector.on_rosout(mono(), m.name, m.msg), 50)
            if LocalPlan is not None:
                for key, topic in (('lane', '/plan/lane'), ('gap', '/plan/gap')):
                    self.create_subscription(LocalPlan, topic, lambda m, k=key: collector.on_plan(
                        k, mono(), m.confidence, [(p.x, p.y) for p in m.points]), 10)
            else:
                self.get_logger().warn('race_msgs 없음: /plan/* 은 표시 안 함 (skeleton 워크스페이스 source 확인)')
            self.create_timer(0.05, collector.tick)
            # 실행 중인 노드에서 파라미터 읽기 (주행 코드가 바뀌어도 자동으로 맞춤, 3초마다)
            self.param_targets = {
                'v4': ('fast_disparity', ['car_width', 'lidar_to_front', 'lidar_to_rear', 'max_steer_rad']),
                'gap': ('gap_planner', ['corridor_side_max']),
            }
            self.clients_ = {}
            self.pending = {}
            self.create_timer(3.0, self.read_params)
            self.read_params()

        def read_params(self):
            nodes = self.get_node_names_and_namespaces()
            for key, (pattern, names) in self.param_targets.items():
                if self.pending.get(key) is not None and not self.pending[key].done():
                    continue
                match = [(n, ns) for n, ns in nodes if pattern in n and n != 'c2_viz']
                if not match:
                    continue
                name, ns = match[0]
                full = (ns.rstrip('/') + '/' + name) if ns not in ('', '/') else '/' + name
                client = self.clients_.get(full)
                if client is None:
                    client = self.clients_[full] = self.create_client(GetParameters, full + '/get_parameters')
                if not client.service_is_ready():
                    continue
                req = GetParameters.Request()
                req.names = names
                fut = client.call_async(req)
                self.pending[key] = fut
                fut.add_done_callback(lambda f, k=key, ns_=names: self.on_params(k, ns_, f))

        def on_params(self, key, names, fut):
            try:
                values = fut.result().values
            except Exception:
                return
            out = {}
            for name, v in zip(names, values):
                if v.type == 3:            # double
                    out[name] = v.double_value
                elif v.type == 2:          # integer
                    out[name] = float(v.integer_value)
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
    ap.add_argument('--port', type=int, default=8090)
    ap.add_argument('--scan', default='/scan')
    ap.add_argument('--corridor', type=float, default=0.7,
                    help='측면 벽 기준 초기값 (gap_planner 노드가 있으면 거기서 읽은 값으로 바뀜)')
    ap.add_argument('--v4-file', default='~/fast_disparity_node_v4.py', help='차체 치수 읽을 v4 파일')
    ap.add_argument('--axle', type=float, default=0.255, help='라이다 → 후륜축 거리 (m)')
    ap.add_argument('--wheelbase', type=float, default=0.33)
    ap.add_argument('--no-record', action='store_true', help='~/c2_viz_rec/ 자동 저장 끄기')
    ap.add_argument('--record', action='store_true', help=argparse.SUPPRESS)   # 예전 옵션 호환 (기본이 저장)
    ap.add_argument('--save-dir', default='~/c2_viz_saves')
    ap.add_argument('--replay', help='저장한 .jsonl 다시 보기 (ROS 불필요)')
    args = ap.parse_args()
    args.geo = v4_geometry(args.v4_file)

    if args.replay:
        source = Replay(args.replay, args)
        url = f'http://localhost:{args.port}'
        print(f'다시 보기: {args.replay} ({len(source.frames)} 프레임) → {url}')
        ThreadingHTTPServer(('0.0.0.0', args.port), make_handler(source, args)).serve_forever()
        return

    collector = Collector(args)
    if not args.no_record:
        rec_dir = Path('~/c2_viz_rec').expanduser()
        rec_dir.mkdir(parents=True, exist_ok=True)
        rec_path = rec_dir / f'c2viz_{datetime.now():%m%d_%H%M%S}.jsonl'
        collector.record = rec_path.open('w', buffering=1)
        print(f'기록: {rec_path}')
    server = ThreadingHTTPServer(('0.0.0.0', args.port), make_handler(collector, args))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print(f'브라우저: http://<Jetson IP>:{args.port}  (예: http://172.16.64.131:{args.port})  종료: Ctrl+C')
    print('차체 치수·조향 한계·측면 벽 기준은 실행 중인 v4·gap_planner 노드에서 자동으로 읽음 (3초마다)')
    try:
        run_ros(collector, args)
    finally:
        server.shutdown()
        if collector.record is not None:
            collector.record.close()


if __name__ == '__main__':
    main()
