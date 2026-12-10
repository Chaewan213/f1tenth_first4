#!/usr/bin/env python3
"""run_report.py — 주행 기록을 "AI 에게 그대로 줄 수 있는" 분석 패키지로 만든다.

입력
  - devkit run 폴더 (meta.json · events.jsonl · telemetry.csv · bag/)
  - 또는 devkit 없이 녹화한 rosbag2 폴더 (metadata.yaml 이 있는 폴더)

사용
  python3 run_report.py ~/devkit_runs/20261208_153000_gap_v2 --zip
  python3 run_report.py ~/bags/test1 --zip --whatif confirm_frames=10 --whatif lane_conf_low=0.2,gap_conf_high=0.5

출력 (<입력>/ai_report/)
  summary.md          ← AI 에게 먼저 읽힐 문서 (요약·원인 추정·표·열 설명·질문 예시)
  timeseries.csv      10 Hz 로 맞춘 시계열 (모든 토픽을 한 표로)
  events.csv          모드 전환·안전 이벤트·정지·마커·파라미터 변경·토픽 끊김
  mode_replay.md      mode_manager 상태머신 재연 + what-if (파라미터를 바꿨다면 전환이 어떻게 됐을지)
  params.yaml         주행 시작 시점 파라미터
  plots/overview.png  전체 시계열, plots/trajectory.png 오도메트리 궤적
  snapshots/*.png     이벤트 전후 장면 (라이다 위에서 본 그림 + 계획점 + 목표점 + 카메라/BEV 프레임)
  --zip 이면 <입력>/ai_report_<시각>.zip 을 만들고 마지막 줄에 그 경로를 출력한다.

의존성: pip install rosbags numpy matplotlib (opencv 는 카메라 프레임용, 없으면 건너뜀)
"""

import argparse
import bisect
import csv
import json
import math
import os
import re
import shutil
import time
import zipfile
from collections import Counter, defaultdict
from pathlib import Path

HERE = Path(__file__).resolve().parent

# ---------------------------------------------------------------- 팀 스택 토픽 이름
T_SCAN, T_ODOM = "/scan", "/odom"
T_DRIVE, T_DRIVE_RAW = "/drive", "/drive_raw"
T_LANE, T_GAP, T_ACTIVE = "/plan/lane", "/plan/gap", "/plan/active"
T_MODE, T_SAFETY = "/mode", "/safety/status"
T_TARGET = "/tracker/target"
T_DBG_SCAN, T_DBG = "/gap_planner/debug_scan", "/gap_planner/debug"
T_MARKER, T_ROSOUT = "/devkit/marker", "/rosout"
IMAGE_PREF = ["/lane/debug_bev", "/flir_camera/image_raw"]

# 우리 노드 기본값 (meta.json 에 값이 없을 때만 사용). 재연 결과에 "기본값 가정"으로 표시한다.
MODE_DEFAULTS = {"lane_conf_high": 0.6, "lane_conf_low": 0.3, "gap_conf_high": 0.75, "gap_conf_low": 0.25,
                 "confirm_frames": 5, "plan_timeout": 0.3, "rate_hz": 50.0, "force_mode": "AUTO"}

LOCALPLAN_FALLBACK = """std_msgs/Header header
geometry_msgs/Point[] points
float32 speed_limit
float32 free_distance
float32 confidence
uint8 SOURCE_LANE=0
uint8 SOURCE_GAP=1
uint8 source
"""
ACKERMANN = [
    ("ackermann_msgs/msg/AckermannDrive",
     "float32 steering_angle\nfloat32 steering_angle_velocity\nfloat32 speed\nfloat32 acceleration\nfloat32 jerk\n"),
    ("ackermann_msgs/msg/AckermannDriveStamped", "std_msgs/Header header\nAckermannDrive drive\n"),
]

LEVELS = {10: "DEBUG", 20: "INFO", 30: "WARN", 40: "ERROR", 50: "FATAL"}


def default_laser_x(notes):
    """그림에서 라이다 점을 base_link 로 옮길 x 오프셋: 레포 race_params.yaml 의 gap_planner laser_x_offset."""
    f = HERE.parent.parent / "race_bringup" / "config" / "race_params.yaml"
    if f.exists():
        m = re.search(r"^\s*laser_x_offset:\s*([-+0-9.eE]+)", f.read_text(encoding="utf-8"), re.M)
        if m:
            return float(m.group(1)), f"race_params.yaml 의 laser_x_offset={m.group(1)}"
    notes.append("laser_x_offset 을 찾지 못해 스냅샷의 라이다 점을 오프셋 0 으로 그림 (--laser-x 로 지정 가능)")
    return 0.0, "기본 0 (확인필요)"


def fnum(v):
    if v is None or v == "":
        return None
    try:
        x = float(v)
        return x if math.isfinite(x) else None
    except (TypeError, ValueError):
        return None


def r3(v, nd=3):
    return None if v is None else round(v, nd)


def fmt(v, nd=2, unit=""):
    if v is None:
        return "—"
    if isinstance(v, float):
        return f"{v:.{nd}f}{unit}"
    return f"{v}{unit}"


# ================================================================= 입력 읽기
def load_run(path):
    p = Path(path).expanduser().resolve()
    run = {"dir": p, "meta": {}, "events": [], "telemetry": [], "bag": None, "notes": []}
    if (p / "meta.json").exists():
        run["meta"] = json.loads((p / "meta.json").read_text(encoding="utf-8"))
    if (p / "events.jsonl").exists():
        for line in (p / "events.jsonl").read_text(encoding="utf-8").splitlines():
            try:
                run["events"].append(json.loads(line))
            except json.JSONDecodeError:
                pass
    if (p / "telemetry.csv").exists():
        with open(p / "telemetry.csv", encoding="utf-8") as f:
            for row in csv.DictReader(f):
                run["telemetry"].append(row)
    if (p / "metadata.yaml").exists():
        run["bag"] = p
    elif (p / "bag" / "metadata.yaml").exists():
        run["bag"] = p / "bag"
    elif (p / "bag").is_dir() and not (p / "bag" / "MOCK_NO_BAG.txt").exists():
        run["notes"].append("bag/ 폴더는 있지만 metadata.yaml 이 없습니다 → 녹화가 정상 종료되지 않았습니다 "
                            "(전원 차단·강제 종료). 이 bag 은 읽지 않았습니다. "
                            "복구 방법은 ROS 2 Humble 의 `ros2 bag reindex` 지원 여부 확인필요.")
    if not run["meta"] and not run["bag"] and not run["telemetry"]:
        raise SystemExit(f"[ERR] {p} 에 meta.json / telemetry.csv / metadata.yaml 이 없습니다.")
    return run


def make_typestore():
    from rosbags.typesys import Stores, get_typestore, get_types_from_msg
    ts = get_typestore(Stores.ROS2_HUMBLE)
    add = {}
    for name, text in ACKERMANN:
        add.update(get_types_from_msg(text, name))
    lp = None
    for cand in [HERE.parent.parent / "race_msgs" / "msg" / "LocalPlan.msg"] + \
            [Path(x) / "share" / "race_msgs" / "msg" / "LocalPlan.msg"
             for x in os.environ.get("AMENT_PREFIX_PATH", "").split(":") if x]:
        if cand.exists():
            lp = cand.read_text(encoding="utf-8")
            break
    add.update(get_types_from_msg(lp or LOCALPLAN_FALLBACK, "race_msgs/msg/LocalPlan"))
    ts.register(add)
    return ts


def register_unknown(ts, msgtypes, notes):
    """bag 에 있는데 typestore 에 없는 타입을 AMENT_PREFIX_PATH 의 .msg 로 등록 시도 (예: vesc_msgs)."""
    from rosbags.typesys import get_types_from_msg
    prefixes = [x for x in os.environ.get("AMENT_PREFIX_PATH", "").split(":") if x]
    for mt in sorted(msgtypes):
        if mt in ts.fielddefs:
            continue
        pkg, _, name = mt.split("/")
        found = None
        for pre in prefixes:
            f = Path(pre) / "share" / pkg / "msg" / f"{name}.msg"
            if f.exists():
                found = f
                break
        if not found:
            notes.append(f"메시지 정의를 못 찾아 읽지 않은 타입: {mt} (ROS 와 워크스페이스를 source 하고 실행하면 읽힘)")
            continue
        try:
            ts.register(get_types_from_msg(found.read_text(encoding="utf-8"), mt))
        except Exception as e:
            notes.append(f"{mt} 등록 실패: {e}")


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def read_bag(bag_dir, notes, want_images=True):
    """pass 1: 이미지 외 전부 디코드. 반환 dict(topic -> list[(t_sec, value)]), topic 통계, 이미지 연결."""
    import numpy as np
    from rosbags.highlevel import AnyReader
    ts = make_typestore()
    data = defaultdict(list)
    stats = {}
    with AnyReader([Path(bag_dir)], default_typestore=ts) as reader:
        register_unknown(ts, {c.msgtype for c in reader.connections}, notes)
        image_conns, conns = [], []
        for c in reader.connections:
            stats.setdefault(c.topic, {"type": c.msgtype, "count": 0, "times": []})
            if c.msgtype in ("sensor_msgs/msg/Image", "sensor_msgs/msg/CompressedImage"):
                image_conns.append(c)
                stats[c.topic]["count"] += int(getattr(c, "msgcount", 0) or 0)
            else:
                conns.append(c)
        bad = Counter()
        for c, t_ns, raw in reader.messages(connections=conns):
            t = t_ns * 1e-9
            st = stats[c.topic]
            st["count"] += 1
            st["times"].append(t)
            try:
                m = reader.deserialize(raw, c.msgtype)
            except Exception:
                bad[c.topic] += 1
                continue
            tp, mt = c.topic, c.msgtype
            if mt == "nav_msgs/msg/Odometry":
                p = m.pose.pose
                data[tp].append((t, {"v": float(m.twist.twist.linear.x), "x": float(p.position.x),
                                     "y": float(p.position.y), "yaw": yaw_of(p.orientation)}))
            elif mt == "ackermann_msgs/msg/AckermannDriveStamped":
                data[tp].append((t, {"speed": float(m.drive.speed), "steer": float(m.drive.steering_angle)}))
            elif mt == "race_msgs/msg/LocalPlan":
                pts = np.array([[q.x, q.y] for q in m.points], dtype=np.float32).reshape(-1, 2)
                data[tp].append((t, {"conf": float(m.confidence), "n": len(m.points),
                                     "speed_limit": float(m.speed_limit), "free": float(m.free_distance),
                                     "source": int(m.source), "pts": pts,
                                     "stamp": (int(m.header.stamp.sec), int(m.header.stamp.nanosec)),
                                     "frame": m.header.frame_id}))
            elif mt == "sensor_msgs/msg/LaserScan":
                data[tp].append((t, {"a0": float(m.angle_min), "da": float(m.angle_increment),
                                     "r": np.asarray(m.ranges, dtype=np.float32)}))
            elif mt == "std_msgs/msg/String":
                data[tp].append((t, str(m.data)))
            elif mt == "geometry_msgs/msg/PointStamped":
                data[tp].append((t, {"x": float(m.point.x), "y": float(m.point.y)}))
            elif mt == "rcl_interfaces/msg/Log":
                data[tp].append((t, {"level": LEVELS.get(int(m.level), str(m.level)), "name": m.name,
                                     "msg": m.msg}))
            elif mt.endswith("VescStateStamped"):
                v = getattr(m.state, "voltage_input", None)
                if v is not None:
                    data["battery"].append((t, float(v)))
        for tp, n in bad.items():
            notes.append(f"{tp}: {n}개 메시지 디코드 실패 (메시지 정의가 녹화 당시와 다를 수 있음)")
    return data, stats, (image_conns if want_images else [])


def grab_images(bag_dir, image_conns, times, tol=0.3):
    """pass 2: 스냅샷 시각마다 가장 가까운 이미지 한 장씩 (topic 우선순위대로)."""
    if not image_conns or not times:
        return {}
    import numpy as np
    from rosbags.highlevel import AnyReader
    try:
        import cv2
    except ImportError:
        cv2 = None
    ts = make_typestore()
    order = sorted(image_conns, key=lambda c: IMAGE_PREF.index(c.topic) if c.topic in IMAGE_PREF else 99)
    best = {}  # snapshot idx -> (dt, topic, msgtype, raw)
    with AnyReader([Path(bag_dir)], default_typestore=ts) as reader:
        conns = [c for c in reader.connections if c.topic == order[0].topic]
        for c, t_ns, raw in reader.messages(connections=conns):
            t = t_ns * 1e-9
            k = bisect.bisect_left(times, t)
            for i in (k - 1, k):
                if 0 <= i < len(times):
                    dt = abs(times[i] - t)
                    if dt <= tol and (i not in best or dt < best[i][0]):
                        best[i] = (dt, c.topic, c.msgtype, bytes(raw))
        out = {}
        for i, (dt, topic, mt, raw) in best.items():
            try:
                m = reader.deserialize(raw, mt)
                img = None
                if mt.endswith("CompressedImage"):
                    if cv2 is not None:
                        img = cv2.imdecode(np.frombuffer(m.data, np.uint8), cv2.IMREAD_COLOR)
                        img = img[:, :, ::-1] if img is not None else None
                else:
                    h, w, enc = int(m.height), int(m.width), m.encoding.lower()
                    buf = np.frombuffer(m.data, np.uint8)
                    if enc in ("rgb8", "bgr8"):
                        img = buf.reshape(h, int(m.step))[:, : w * 3].reshape(h, w, 3)
                        img = img[:, :, ::-1] if enc == "bgr8" else img
                    elif enc in ("mono8", "8uc1"):
                        img = buf.reshape(h, int(m.step))[:, :w]
                    elif enc.startswith("bayer"):
                        b = buf.reshape(h, int(m.step))[:, :w]
                        code = {"bayer_rggb8": "COLOR_BayerRG2RGB", "bayer_bggr8": "COLOR_BayerBG2RGB",
                                "bayer_gbrg8": "COLOR_BayerGB2RGB", "bayer_grbg8": "COLOR_BayerGR2RGB"}.get(enc)
                        img = cv2.cvtColor(b, getattr(cv2, code)) if (cv2 is not None and code) else b[::2, ::2]
                if img is not None and img.shape[1] > 640:
                    s = max(1, img.shape[1] // 640)
                    img = img[::s, ::s]
                if img is not None:
                    out[i] = (topic, dt, img)
            except Exception:
                pass
    return out


# ================================================================= 시계열 만들기
class Series:
    """(t, value) 목록에서 "t 시점의 최신값" 을 빠르게 찾는다."""

    def __init__(self, items):
        self.t = [a for a, _ in items]
        self.v = [b for _, b in items]

    def at(self, t, max_age=None):
        i = bisect.bisect_right(self.t, t) - 1
        if i < 0:
            return None, None
        age = t - self.t[i]
        if max_age is not None and age > max_age:
            return None, age
        return self.v[i], age

    def __len__(self):
        return len(self.t)


TS_COLS = ["t", "mode", "safety", "odom_v", "odom_x", "odom_y", "odom_yaw", "cmd_speed", "cmd_steer",
           "raw_speed", "raw_steer", "lane_conf", "lane_n", "lane_speed_limit", "lane_age", "gap_conf", "gap_n",
           "gap_speed_limit", "gap_free", "gap_age", "active_src", "active_speed_limit", "active_free",
           "active_age", "target_x", "target_y", "pp_curvature", "scan_front", "scan_left", "scan_right",
           "battery_v", "speed_limiter", "marker"]

COL_GUIDE = {
    "t": "기록 시작 기준 초",
    "mode": "/mode (mode_manager 출력: LANE / GAP / SAFE)",
    "safety": "/safety/status (OK / AEB / SCAN_TIMEOUT / ODOM_TIMEOUT / CMD_TIMEOUT)",
    "odom_v": "/odom 실제 속도 [m/s]", "odom_x/odom_y/odom_yaw": "/odom 위치 [m]·방향 [rad] (시작점 기준, 드리프트 있음)",
    "cmd_speed/cmd_steer": "/drive = safety_filter 를 거친 최종 명령 [m/s, rad]",
    "raw_speed/raw_steer": "/drive_raw = tracker 가 낸 명령 (safety 이전)",
    "lane_conf/lane_n/lane_speed_limit": "/plan/lane 신뢰도·경로점 수·속도 상한",
    "lane_age/gap_age/active_age": "해당 토픽의 마지막 메시지 이후 경과 [s]. plan_timeout(기본 0.3) 넘으면 '신선하지 않음'",
    "gap_conf/gap_n/gap_speed_limit/gap_free": "/plan/gap 통로 신뢰도(0/0.5/1.0)·점 수·속도 상한·정면 여유거리",
    "active_src/active_speed_limit/active_free": "/plan/active = mode_manager 가 고른 계획 (전환 직후 감속 포함)",
    "target_x/target_y": "/tracker/target = Pure Pursuit 목표점 (차량 기준, x 전방, y 좌측)",
    "pp_curvature": "목표점으로 계산한 곡률 2y/(x²+y²) [1/m]",
    "scan_front/scan_left/scan_right": "/scan 의 정면 ±15°, 좌 60~120°, 우 −120~−60° 최소 거리 [m]",
    "battery_v": "배터리 전압 [V]",
    "speed_limiter": "tracker 속도를 실제로 묶은 요인 (아래 '속도 제한 요인' 참고)",
    "marker": "devkit 마커 (주행 중 사람이 누른 표시)",
}


def scan_sectors(sc):
    import numpy as np
    if sc is None:
        return None, None, None
    r = sc["r"]
    a = sc["a0"] + sc["da"] * np.arange(len(r))
    d = np.degrees(a)
    ok = np.isfinite(r) & (r > 0.05)

    def mn(mask):
        m = ok & mask
        return float(r[m].min()) if m.any() else None
    return mn((d >= -15) & (d <= 15)), mn((d >= 60) & (d <= 120)), mn((d >= -120) & (d <= -60))


def build_timeseries_from_bag(data, t0, t1, params, hz=10.0):
    S = {k: Series(v) for k, v in data.items()}
    E = Series([])
    g = lambda k: S.get(k, E)  # noqa: E731
    p = params or {}

    def P(key):
        return fnum(p.get(f"/tracker:{key}"))
    rows = []
    n = int((t1 - t0) * hz) + 1
    for i in range(n):
        t = t0 + i / hz
        row = {"t": round(t - t0, 2)}
        row["mode"] = g(T_MODE).at(t, 1.0)[0]
        row["safety"] = g(T_SAFETY).at(t, 1.0)[0]
        od, _ = g(T_ODOM).at(t, 0.5)
        if od:
            row.update(odom_v=r3(od["v"]), odom_x=r3(od["x"]), odom_y=r3(od["y"]), odom_yaw=r3(od["yaw"]))
        for top, pre in ((T_DRIVE, "cmd"), (T_DRIVE_RAW, "raw")):
            d, _ = g(top).at(t, 0.5)
            if d:
                row[f"{pre}_speed"], row[f"{pre}_steer"] = r3(d["speed"]), r3(d["steer"], 4)
        for top, pre in ((T_LANE, "lane"), (T_GAP, "gap"), (T_ACTIVE, "active")):
            pl, age = g(top).at(t)
            if pl is not None:
                row[f"{pre}_age"] = r3(age)
                if age <= 1.0:
                    if pre != "active":
                        row[f"{pre}_conf"], row[f"{pre}_n"] = r3(pl["conf"]), pl["n"]
                    row[f"{pre}_speed_limit"] = r3(pl["speed_limit"])
                    if pre in ("gap", "active"):
                        row[f"{pre}_free"] = r3(pl["free"])
                    if pre == "active":
                        row["active_src"] = "LANE" if pl["source"] == 0 else "GAP"
        tg, _ = g(T_TARGET).at(t, 0.5)
        if tg:
            row["target_x"], row["target_y"] = r3(tg["x"]), r3(tg["y"])
            d2 = tg["x"] ** 2 + tg["y"] ** 2
            row["pp_curvature"] = r3(2 * tg["y"] / d2, 4) if d2 > 1e-6 else None
        sc, _ = g(T_SCAN).at(t, 0.5)
        f, l, rr = scan_sectors(sc)
        row.update(scan_front=r3(f), scan_left=r3(l), scan_right=r3(rr))
        b, _ = g("battery").at(t, 2.0)
        row["battery_v"] = r3(b, 2)
        mk = [v for tt, v in data.get(T_MARKER, []) if t - 0.5 / hz < tt <= t + 0.5 / hz]
        row["marker"] = " | ".join(mk) if mk else None
        row["speed_limiter"] = limiter(row, P, p)
        rows.append(row)
    return rows


def limiter(row, P, p):
    """tracker 의 compute_speed 와 같은 식으로 무엇이 속도를 묶었는지 추정."""
    mode, safety = row.get("mode"), row.get("safety")
    if safety and safety != "OK":
        return f"safety:{safety}"
    if mode == "SAFE":
        return "mode_SAFE"
    age = row.get("active_age")
    timeout = fnum(p.get("/tracker:plan_timeout")) or 0.3
    if age is None or age > timeout:
        return "plan_stale"
    src = row.get("active_src")
    if not src:
        return None
    pre = "lane" if src == "LANE" else "gap"
    cands = {}
    vmax = P(f"{pre}.v_max")
    if vmax is not None:
        cands["v_max"] = vmax
    sl = row.get("active_speed_limit")
    if sl is not None:
        own = row.get(f"{pre}_speed_limit")
        cands["transition_hold" if (own is not None and sl < own - 1e-3) else "plan_speed_limit"] = sl
    k = row.get("pp_curvature")
    alat = P("a_lat_max")
    if k is not None and alat and abs(k) > 1e-6:
        cands["curvature"] = math.sqrt(alat / abs(k))
    fr, ab, sm = row.get("active_free"), P("a_brake"), P("stop_margin")
    if fr is not None and fr >= 0 and ab is not None and sm is not None:
        cands["free_distance"] = math.sqrt(2 * ab * max(fr - sm, 0.0))
    if not cands:
        return None
    name = min(cands, key=cands.get)
    raw, cmd = row.get("raw_speed"), row.get("cmd_speed")
    if raw is not None and raw < cands[name] - 0.08:
        name = "accel_ramp" if raw > 0.02 else "tracker_zero(plan 비었음/PP 실패)"
    if raw is not None and cmd is not None and cmd < raw - 0.05:
        name += "+safety_clip"
    return name


def build_timeseries_from_telemetry(tel):
    rows = []
    for r in tel:
        row = {"t": fnum(r.get("t"))}
        for k, v in r.items():
            if k == "t":
                continue
            x = fnum(v)
            row[k] = x if x is not None else (v or None)
        rows.append(row)
    return rows


# ================================================================= 분석
def changes(items):
    out, last = [], object()
    for t, v in items:
        if v != last:
            out.append((t, v))
            last = v
    return out


def segments(items, t_end):
    ch = changes(items)
    return [(t, ch[i + 1][0] if i + 1 < len(ch) else t_end, v) for i, (t, v) in enumerate(ch)]


def row_at(rows, t):
    if not rows:
        return {}
    i = bisect.bisect_left([r["t"] for r in rows], t)
    return rows[min(i, len(rows) - 1)]


def stop_episodes(rows, min_dur=0.5, v_thr=0.08):
    key = "odom_v" if any(r.get("odom_v") is not None for r in rows) else "cmd_speed"
    eps, start = [], None
    for r in rows:
        v = r.get(key)
        stopped = v is not None and abs(v) < v_thr
        if stopped and start is None:
            start = r["t"]
        if not stopped and start is not None:
            if r["t"] - start >= min_dur:
                eps.append((start, r["t"]))
            start = None
    if start is not None and rows and rows[-1]["t"] - start >= min_dur:
        eps.append((start, rows[-1]["t"]))
    return eps, key


def stop_reason(rows, t0, t1, first_t, last_t, p):
    r = row_at(rows, t0 + 0.2)
    if t0 <= first_t + 0.3:
        return "출발 전 정지", r
    if t1 >= last_t - 0.3:
        return "기록 종료 시점 정지", r
    s, m = r.get("safety"), r.get("mode")
    if s and s != "OK":
        return f"safety_filter 가 막음: {s}" + (f" (정면 {fmt(r.get('scan_front'))} m)" if s == "AEB" else ""), r
    if m == "SAFE":
        la, ga = r.get("lane_age"), r.get("gap_age")
        return f"mode_manager 가 SAFE (두 계획 모두 신선하지 않음: lane_age={fmt(la)}s, gap_age={fmt(ga)}s)", r
    lim = r.get("speed_limiter") or ""
    if lim == "plan_stale":
        return f"tracker 가 계획을 못 받음 (/plan/active 경과 {fmt(r.get('active_age'))}s)", r
    if "free_distance" in lim:
        return f"정면 여유거리로 감속 (active_free={fmt(r.get('active_free'))} m)", r
    if r.get("active_speed_limit") is not None and r["active_speed_limit"] < 0.05:
        return f"플래너가 속도 상한 0 을 냄 ({r.get('active_src')}, lane_conf={fmt(r.get('lane_conf'))})", r
    if r.get("raw_speed") is not None and r["raw_speed"] < 0.05:
        return f"tracker 출력 0 ({lim or '원인 미상'})", r
    if r.get("cmd_speed") is not None and r["cmd_speed"] > 0.2:
        return "명령은 있는데 차가 안 움직임 → VESC·배터리·모터·바퀴 걸림 확인", r
    return "원인 미상 (timeseries.csv 의 해당 구간 확인)", r


def dropouts(stats, t0, topics):
    out = []
    for tp in topics:
        st = stats.get(tp)
        if not st or len(st["times"]) < 5:
            continue
        ts = st["times"]
        dts = sorted(b - a for a, b in zip(ts, ts[1:]))
        med = dts[len(dts) // 2]
        thr = max(5 * med, 0.25)
        for a, b in zip(ts, ts[1:]):
            if b - a > thr:
                out.append({"topic": tp, "t": round(a - t0, 2), "gap_s": round(b - a, 3), "normal_s": round(med, 3)})
    return out


def topic_table(stats, t0, t1):
    rows = []
    dur = max(t1 - t0, 1e-6)
    for tp, st in sorted(stats.items()):
        ts = st["times"]
        if len(ts) >= 2:
            dts = sorted(b - a for a, b in zip(ts, ts[1:]))
            p99 = dts[min(len(dts) - 1, int(len(dts) * 0.99))]
            maxgap = dts[-1]
        else:
            p99 = maxgap = None
        rows.append({"topic": tp, "type": st["type"], "count": st["count"], "hz": round(st["count"] / dur, 1),
                     "p99_gap": r3(p99), "max_gap": r3(maxgap)})
    return rows


def is_lap(detail):
    try:
        return json.loads(detail).get("tag") == "lap"
    except (ValueError, AttributeError):
        return bool(re.search(r'"tag":\s*"lap"', detail or ""))


def norm_msg(s):
    return re.sub(r"-?\d+(\.\d+)?", "#", s)[:160]


# ================================================================= mode_manager 재연 (mode_core.hpp 와 같은 로직)
class ModeSM:
    """race_control/mode_core.hpp (Jetson PlanReceipt 판) 의 Python 이식.

    - 확인 횟수는 '서로 다른 새 관측' 단위로 센다 (LANE↔GAP 전환은 두 계획 모두 새 관측이 있어야 1회).
    - 현재 모드의 입력이 끊기면(fresh 아님) 즉시 SAFE.
    """

    def __init__(self, p, init="SAFE"):
        self.p = p
        self.mode = init if init in ("LANE", "GAP", "SAFE") else "SAFE"
        self._reset()

    def _reset(self):
        self.pending, self.counter, self.lane_seen, self.gap_seen = "SAFE", 0, False, False

    def _consider(self, cand, lane_new, gap_new, need_both):
        if cand == "SAFE":
            self._reset()
            return
        if cand != self.pending:
            self._reset()
            self.pending = cand
        self.lane_seen = self.lane_seen or lane_new
        self.gap_seen = self.gap_seen or gap_new
        ev = (self.lane_seen and self.gap_seen) if need_both else \
            (self.lane_seen if cand == "LANE" else self.gap_seen)
        if not ev:
            return
        self.lane_seen = self.gap_seen = False
        self.counter += 1
        if self.counter >= max(1, int(self.p["confirm_frames"])):
            self.mode = cand

    def step(self, lane_fresh, gap_fresh, lc, gc, lane_new=True, gap_new=True):
        p = self.p
        lane_ok = lane_fresh and math.isfinite(lc) and p["lane_conf_high"] <= lc <= 1.0
        lane_bad = (not lane_fresh) or lc < p["lane_conf_low"]
        gap_ok = gap_fresh and math.isfinite(gc) and p["gap_conf_high"] <= gc <= 1.0
        gap_bad = (not gap_fresh) or gc < p["gap_conf_low"]
        before = self.mode
        fm = p.get("force_mode", "AUTO")
        if fm in ("LANE", "GAP"):
            self.mode = fm if (lane_fresh if fm == "LANE" else gap_fresh) else "SAFE"
        else:
            if (self.mode == "LANE" and not lane_fresh) or (self.mode == "GAP" and not gap_fresh):
                self.mode = "SAFE"
                self._reset()
            if self.mode == "SAFE":
                cand = "SAFE"
                if lane_ok and gap_ok:
                    cand = "LANE"          # initial_mode 기본값
                elif lane_ok:
                    cand = "LANE"
                elif gap_ok:
                    cand = "GAP"
                self._consider(cand, lane_new, gap_new, False)
            elif self.mode == "LANE":
                self._consider("GAP" if (lane_bad and gap_ok) else "SAFE", lane_new, gap_new, True)
            else:
                self._consider("LANE" if (gap_bad and lane_ok) else "SAFE", lane_new, gap_new, True)
        if self.mode != before and self.mode != "SAFE":
            self._reset()
        return self.mode


def plan_valid(v):
    """mode_manager_node.cpp valid_plan(): 점 있음, frame base_link, confidence 0~1, 값 유한."""
    return (v["n"] > 0 and v.get("frame", "base_link") == "base_link" and math.isfinite(v["conf"])
            and 0.0 <= v["conf"] <= 1.0 and math.isfinite(v["speed_limit"]) and v["speed_limit"] >= 0.0
            and math.isfinite(v["free"]))


def replay_modes(data, params, t_end, init="SAFE"):
    """bag 수신 시각으로 PlanReceipt 를 흉내: header stamp 가 같은 메시지는 새 관측이 아니고 수신 시각도 갱신하지 않음."""
    lane, gap = data.get(T_LANE, []), data.get(T_GAP, [])
    if not lane and not gap:
        return None
    rx = sorted([(t, "lane", v) for t, v in lane] + [(t, "gap", v) for t, v in gap], key=lambda x: x[0])
    tick = 1.0 / params["rate_hz"]
    t = rx[0][0]
    out, j = [], 0
    last = {"lane": None, "gap": None}      # (수신 시각, 메시지)
    new = {"lane": False, "gap": False}
    sm = ModeSM(params, init)
    while t <= t_end:
        while j < len(rx) and rx[j][0] <= t:
            tt, k, v = rx[j]
            prev = last[k]
            if prev is None or v.get("stamp") is None or v.get("stamp") != prev[1].get("stamp"):
                last[k] = (tt, v)
                new[k] = True
            j += 1
        fresh = {k: (last[k] is not None and plan_valid(last[k][1]) and t - last[k][0] < params["plan_timeout"])
                 for k in last}
        lc = last["lane"][1]["conf"] if last["lane"] else 0.0
        gc = last["gap"][1]["conf"] if last["gap"] else 0.0
        out.append((t, sm.step(fresh["lane"], fresh["gap"], lc, gc, new["lane"], new["gap"])))
        new = {"lane": False, "gap": False}
        t += tick
    return out


def mode_stats(seq, t_end, short=1.0):
    segs = segments(seq, t_end)
    tr = Counter()
    for (_, _, a), (_, _, b) in zip(segs, segs[1:]):
        tr[f"{a}→{b}"] += 1
    time_in = Counter()
    for a, b, m in segs:
        time_in[m] += b - a
    shorts = sum(1 for a, b, m in segs[1:-1] if b - a < short)
    return {"L→G": tr.get("LANE→GAP", 0), "G→L": tr.get("GAP→LANE", 0),
            "→SAFE": tr.get("LANE→SAFE", 0) + tr.get("GAP→SAFE", 0),
            "short": shorts, "time": {k: round(v, 1) for k, v in time_in.items()}, "segs": segs}


def mode_params_from_meta(meta, notes):
    p, assumed = dict(MODE_DEFAULTS), []
    vals = meta.get("params", {}) or {}
    for k in p:
        v = vals.get(f"/mode_manager:{k}")
        if v is None:
            assumed.append(k)
        else:
            p[k] = v
    p["confirm_frames"] = int(p["confirm_frames"])
    return p, assumed


# ================================================================= 그림
def plot_overview(rows, events, out_png, mp):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    t = [r["t"] for r in rows]
    col = lambda k: [r.get(k) if isinstance(r.get(k), (int, float)) else float("nan") for r in rows]  # noqa: E731
    fig, ax = plt.subplots(4, 1, figsize=(14, 10), sharex=True)
    colors = {"LANE": "#a78bfa", "GAP": "#22d3ee", "SAFE": "#ef4444"}
    for a in ax:
        for s, e, m in segments([(r["t"], r.get("mode")) for r in rows], t[-1] if t else 0):
            if m in colors:
                a.axvspan(s, e, color=colors[m], alpha=0.10, lw=0)
    ax[0].plot(t, col("odom_v"), label="odom_v (실제)", lw=1.4)
    ax[0].plot(t, col("raw_speed"), label="raw_speed (tracker)", lw=0.9)
    ax[0].plot(t, col("cmd_speed"), label="cmd_speed (/drive)", lw=0.9, ls="--")
    ax[0].set_ylabel("m/s")
    ax[0].legend(loc="upper right", fontsize=8)
    ax[1].plot(t, col("lane_conf"), label="lane_conf", color="#7c3aed")
    ax[1].plot(t, col("gap_conf"), label="gap_conf", color="#0891b2")
    for k, c in (("lane_conf_high", "#7c3aed"), ("lane_conf_low", "#7c3aed"), ("gap_conf_high", "#0891b2"),
                 ("gap_conf_low", "#0891b2")):
        ax[1].axhline(mp[k], color=c, ls=":", lw=0.8)
    ax[1].set_ylabel("confidence")
    ax[1].set_ylim(-0.05, 1.05)
    ax[1].legend(loc="upper right", fontsize=8)
    ax[2].plot(t, col("cmd_steer"), label="cmd_steer", lw=0.9)
    ax[2].set_ylabel("rad")
    ax[2].legend(loc="upper right", fontsize=8)
    ax[3].plot(t, col("scan_front"), label="scan_front", lw=0.9)
    ax[3].plot(t, col("scan_left"), label="scan_left", lw=0.6)
    ax[3].plot(t, col("scan_right"), label="scan_right", lw=0.6)
    ax[3].set_ylabel("m")
    ax[3].set_ylim(0, 5)
    ax[3].legend(loc="upper right", fontsize=8)
    ax[3].set_xlabel("t [s]  (배경색: 보라=LANE, 청록=GAP, 빨강=SAFE / 세로선: 빨강=안전, 보라=마커, 회색=파라미터 변경)")
    for e in events:
        c = {"safety": "red", "marker": "purple", "param_change": "gray"}.get(e["type"])
        if c:
            for a in ax:
                a.axvline(e["t"], color=c, lw=0.8, alpha=0.7)
    fig.tight_layout()
    fig.savefig(out_png, dpi=80)
    plt.close(fig)


def plot_trajectory(rows, events, out_png):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    pts = [(r["odom_x"], r["odom_y"], r.get("mode")) for r in rows
           if r.get("odom_x") is not None and r.get("odom_y") is not None]
    if len(pts) < 5:
        return False
    fig, ax = plt.subplots(figsize=(8, 8))
    colors = {"LANE": "#7c3aed", "GAP": "#0891b2", "SAFE": "#ef4444"}
    for m, c in colors.items():
        xs = [x for x, y, mm in pts if mm == m]
        ys = [y for x, y, mm in pts if mm == m]
        ax.scatter(xs, ys, s=3, color=c, label=m)
    for e in events:
        if e["type"] in ("safety", "marker", "stop"):
            r = row_at(rows, e["t"])
            if r.get("odom_x") is not None:
                ax.annotate(e["type"][0].upper(), (r["odom_x"], r["odom_y"]), color="red", fontsize=9)
    ax.set_aspect("equal")
    ax.set_title("odom 궤적 (시작점 기준, 드리프트 있음) — S/M=안전·마커/정지 위치")
    ax.legend()
    fig.savefig(out_png, dpi=80)
    plt.close(fig)
    return True


def plot_snapshot(path, t_abs, t0, title, data, rows, img, laser_x, mp):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import numpy as np
    S = {k: Series(v) for k, v in data.items() if k in (T_SCAN, T_DBG_SCAN, T_LANE, T_GAP, T_ACTIVE, T_TARGET)}
    ncol = 3 if img is not None else 2
    fig = plt.figure(figsize=(6 * ncol, 6))
    ax = fig.add_subplot(1, ncol, 1)

    def scan_xy(sc):
        r = sc["r"]
        a = sc["a0"] + sc["da"] * np.arange(len(r))
        ok = np.isfinite(r) & (r > 0.05) & (r < 10)
        return r[ok] * np.cos(a[ok]) + laser_x, r[ok] * np.sin(a[ok])
    if T_SCAN in S:
        sc, age = S[T_SCAN].at(t_abs, 0.5)
        if sc is not None:
            x, y = scan_xy(sc)
            ax.scatter(-y, x, s=2, color="#64748b", label=f"/scan (−{age:.2f}s)")
    if T_DBG_SCAN in S:
        sc, age = S[T_DBG_SCAN].at(t_abs, 0.5)
        if sc is not None:
            x, y = scan_xy(sc)
            ax.scatter(-y, x, s=2, color="#f59e0b", label="debug_scan (플래너가 본 거리)")
    for top, c, lw in ((T_LANE, "#7c3aed", 1.2), (T_GAP, "#0891b2", 1.2), (T_ACTIVE, "#16a34a", 3.0)):
        if top in S:
            pl, age = S[top].at(t_abs, 1.0)
            if pl is not None and len(pl["pts"]):
                ax.plot(-pl["pts"][:, 1], pl["pts"][:, 0], "-o", ms=3, color=c, lw=lw,
                        label=f"{top} conf={pl['conf']:.2f} lim={pl['speed_limit']:.2f} (−{age:.2f}s)")
    if T_TARGET in S:
        tg, _ = S[T_TARGET].at(t_abs, 0.5)
        if tg:
            ax.plot([-tg["y"]], [tg["x"]], "r*", ms=14, label="tracker 목표점")
    ax.add_patch(plt.Rectangle((-0.15, -0.1), 0.3, 0.55, fill=False, color="k"))
    ax.set_xlim(-3, 3)
    ax.set_ylim(-1, 5)
    ax.set_aspect("equal")
    ax.grid(alpha=0.3)
    ax.set_xlabel("← 좌 (+y)        [m]        우 (−y) →")
    ax.set_ylabel("전방 x [m]")
    ax.legend(fontsize=7, loc="upper left")
    ax.set_title(title, fontsize=10)

    ax2 = fig.add_subplot(1, ncol, 2)
    tr = t_abs - t0
    win = [r for r in rows if tr - 4 <= r["t"] <= tr + 4]
    tt = [r["t"] - tr for r in win]
    col = lambda k: [r.get(k) if isinstance(r.get(k), (int, float)) else float("nan") for r in win]  # noqa: E731
    ax2.plot(tt, col("odom_v"), label="odom_v")
    ax2.plot(tt, col("raw_speed"), label="raw_speed", lw=0.8)
    ax2.plot(tt, col("cmd_speed"), label="cmd_speed", lw=0.8, ls="--")
    ax2.plot(tt, col("lane_conf"), label="lane_conf", color="#7c3aed", lw=0.8)
    ax2.plot(tt, col("gap_conf"), label="gap_conf", color="#0891b2", lw=0.8)
    ax2.plot(tt, col("scan_front"), label="scan_front", color="#64748b", lw=0.8)
    ax2.axvline(0, color="red")
    ax2.set_ylim(-0.1, 3.5)
    ax2.set_xlabel("이벤트 기준 t [s]")
    ax2.grid(alpha=0.3)
    ax2.legend(fontsize=7, loc="upper left")
    r0 = row_at(rows, tr)
    ax2.set_title(f"mode={r0.get('mode')} safety={r0.get('safety')} limiter={r0.get('speed_limiter')}", fontsize=9)
    if img is not None:
        ax3 = fig.add_subplot(1, ncol, 3)
        topic, dt, im = img
        ax3.imshow(im, cmap="gray" if im.ndim == 2 else None)
        ax3.set_title(f"{topic} (Δ{dt:.2f}s)", fontsize=9)
        ax3.axis("off")
    fig.tight_layout()
    fig.savefig(path, dpi=75)
    plt.close(fig)


def setup_fonts():
    """한글 라벨이 네모로 나오지 않게 시스템의 한글 폰트를 찾는다 (없으면 그대로)."""
    try:
        import matplotlib
        from matplotlib import font_manager
        for name in ("NanumGothic", "Noto Sans CJK KR", "Noto Sans KR", "Malgun Gothic", "AppleGothic"):
            if any(name in f.name for f in font_manager.fontManager.ttflist):
                matplotlib.rcParams["font.family"] = name
                break
        matplotlib.rcParams["axes.unicode_minus"] = False
    except Exception:
        pass


# ================================================================= 리포트
def md_table(rows, cols, headers=None, limit=None):
    if not rows:
        return "_없음_\n"
    headers = headers or cols
    out = ["| " + " | ".join(headers) + " |", "|" + "---|" * len(cols)]
    for r in rows[:limit] if limit else rows:
        out.append("| " + " | ".join(str(fmt(r.get(c)) if isinstance(r.get(c), float) else
                                         (r.get(c) if r.get(c) is not None else "—")).replace("|", "/")
                                     for c in cols) + " |")
    if limit and len(rows) > limit:
        out.append(f"\n_… {len(rows) - limit}개 더 있음 (events.csv 참고)_")
    return "\n".join(out) + "\n"


SYSTEM_CONTEXT = """\
## AI 에게: 이 차량 소프트웨어 구조 (분석 전에 읽기)

- 대회: F1TENTH, 코스 1/4 = 카메라 차선 구간, 3/4 = 라이다 파이프 통로(+정적 장애물), 3바퀴, 사전 맵 없음.
- 하드웨어: Jetson Orin Nano, FLIR Blackfly S 카메라, YDLiDAR TEA, VESC. ROS 2 Humble.
- 노드 흐름: `/scan → gap_planner → /plan/gap`, `카메라 → lane_planner → /plan/lane`
  → `mode_manager`(두 계획의 confidence 로 LANE/GAP/SAFE 선택, 전환 직후 transition_hold_time 동안 속도 상한)
  → `/plan/active` → `tracker`(Pure Pursuit + 곡률·여유거리 속도 계획) → `/drive_raw`
  → `safety_filter`(TTC 기반 AEB, 센서·명령 timeout) → `/drive` → VESC.
- 좌표: 차량 기준 x = 전방, y = 좌측(+). 계획점은 가까운 순. 단위 m, m/s, rad.
- mode_manager 규칙: LANE→GAP 은 (차선 나쁨 또는 끊김) **그리고** 통로 검출이 confirm_frames 틱 연속일 때,
  GAP→LANE 은 (통로 없음 또는 끊김) **그리고** 차선 좋음이 연속일 때. 둘 다 끊기면 SAFE (tracker 정지).
  '끊김' = 마지막 계획 수신 후 plan_timeout(기본 0.3 s) 경과.
- gap_planner 의 confidence 는 0 / 0.5(한쪽 벽) / 1.0(양쪽 벽) 세 값이다.
- tracker 속도 = min(v_max, plan.speed_limit, √(a_lat_max/|곡률|), √(2·a_brake·(free_distance − stop_margin))),
  가속만 max_accel 로 제한 (감속은 즉시).
"""

QUESTIONS = """\
## 이 패키지로 AI 에게 물어볼 질문 예시

- "summary.md 와 timeseries.csv 를 보고, 정지/AEB 가 난 원인을 시간순으로 설명하고 파라미터 수정안을 근거와 함께 제안해줘."
- "모드 전환이 깜빡이는(짧은 구간) 곳이 있는지, mode_replay.md 의 what-if 결과로 confirm_frames 를 얼마로 할지 판단해줘."
- "speed_limiter 분포를 보고 랩타임을 줄이려면 어떤 제한부터 풀어야 하는지 우선순위를 알려줘 (안전 여유는 유지)."
- "snapshots 의 그림에서 계획점(초록)이 장애물·벽을 지나는 장면이 있는지 확인해줘."
- "이전 run 의 summary.md 와 비교해서 무엇이 좋아지고 나빠졌는지 표로 정리해줘."
"""


def build(args):
    t_start = time.time()
    run = load_run(args.path)
    notes = run["notes"]
    meta = run["meta"]
    out = Path(args.out).expanduser() if args.out else run["dir"] / "ai_report"
    if out.exists():
        shutil.rmtree(out)
    (out / "plots").mkdir(parents=True)
    (out / "snapshots").mkdir()
    setup_fonts()
    if args.laser_x is None:
        args.laser_x, laser_src = default_laser_x(notes)
    else:
        laser_src = "--laser-x 로 지정"

    params = meta.get("params") or {}
    mp, mp_assumed = mode_params_from_meta(meta, notes)
    data, stats, image_conns = {}, {}, []
    if run["bag"]:
        try:
            data, stats, image_conns = read_bag(run["bag"], notes, want_images=not args.no_images)
        except ImportError:
            notes.append("rosbags 가 없어 bag 을 읽지 못했습니다: pip install rosbags")
        except Exception as e:
            notes.append(f"bag 읽기 실패: {type(e).__name__}: {e}")
    all_times = [t for st in stats.values() for t in st["times"][:1] + st["times"][-1:]]
    if meta.get("start_unix"):
        t0 = float(meta["start_unix"])
    elif all_times:
        t0 = min(all_times)
    else:
        t0 = 0.0
    if data:
        t1 = max(all_times)
        rows = build_timeseries_from_bag(data, t0, t1, params)
        src = "bag"
    else:
        rows = build_timeseries_from_telemetry(run["telemetry"])
        t1 = t0 + (rows[-1]["t"] if rows else 0.0)
        src = "telemetry.csv (bag 없음 → 계획점·스캔 그림과 토픽 끊김 분석 불가)"
    rows = [r for r in rows if r.get("t") is not None]
    if not rows:
        raise SystemExit("[ERR] 시계열이 비어 있습니다.")
    first_t, last_t = rows[0]["t"], rows[-1]["t"]

    # ---------- 이벤트 모으기 ----------
    events = []
    for e in run["events"]:
        typ = e.get("type")
        if typ in ("mode_change", "lap_boundary", "safety_change") and data:
            continue    # bag 에서 더 정확하게 다시 만든다
        events.append({"t": round(e.get("rel", (e.get("t", t0) - t0)), 2), "source": "devkit",
                       "type": {"safety_change": "safety", "mode_change": "mode"}.get(typ, typ),
                       "detail": json.dumps(e.get("detail"), ensure_ascii=False)[:300]})
    if data:
        for t, v in changes(data.get(T_MODE, []))[1:]:
            r = row_at(rows, t - t0)
            events.append({"t": round(t - t0, 2), "source": "bag", "type": "mode",
                           "detail": f"→{v} (lane_conf={fmt(r.get('lane_conf'))} age={fmt(r.get('lane_age'))}s, "
                                     f"gap_conf={fmt(r.get('gap_conf'))} age={fmt(r.get('gap_age'))}s)"})
        for t, v in changes(data.get(T_SAFETY, []))[1:]:
            r = row_at(rows, t - t0 - 0.1)
            events.append({"t": round(t - t0, 2), "source": "bag", "type": "safety",
                           "detail": f"→{v} (직전 속도 {fmt(r.get('odom_v'))} m/s, 정면 {fmt(r.get('scan_front'))} m)"})
        if not any(e["type"] == "marker" for e in events):
            for t, v in data.get(T_MARKER, []):
                events.append({"t": round(t - t0, 2), "source": "bag", "type": "marker", "detail": v[:200]})
    elif rows:
        for t, v in changes([(r["t"], r.get("mode")) for r in rows])[1:]:
            events.append({"t": t, "source": "telemetry", "type": "mode", "detail": f"→{v}"})
        for t, v in changes([(r["t"], r.get("safety")) for r in rows])[1:]:
            events.append({"t": t, "source": "telemetry", "type": "safety", "detail": f"→{v}"})

    stops, vkey = stop_episodes(rows)
    stop_rows = []
    for a, b in stops:
        reason, r = stop_reason(rows, a, b, first_t, last_t, params)
        stop_rows.append({"t": a, "dur": round(b - a, 2), "reason": reason, "mode": r.get("mode"),
                          "limiter": r.get("speed_limiter")})
        events.append({"t": a, "source": "analysis", "type": "stop", "detail": f"{b - a:.1f}s · {reason}"})

    drops = dropouts(stats, t0, [T_SCAN, T_ODOM, T_LANE, T_GAP, T_ACTIVE, T_DRIVE, T_DRIVE_RAW, T_MODE]) if stats else []
    for d in drops:
        events.append({"t": d["t"], "source": "analysis", "type": "dropout",
                       "detail": f"{d['topic']} {d['gap_s']}s 끊김 (평소 {d['normal_s']}s)"})
    events.sort(key=lambda e: e["t"])

    # ---------- KPI ----------
    vs = [r[vkey] for r in rows if isinstance(r.get(vkey), (int, float))]
    moving = [v for v in vs if v > 0.1]
    mode_items = [(t - t0, v) for t, v in data.get(T_MODE, [])] if data else [(r["t"], r.get("mode")) for r in rows]
    ms_actual = mode_stats(mode_items, last_t) if mode_items else None
    lap_ts = [t for (t, v), (_, prev) in zip(changes(mode_items)[1:], changes(mode_items)) if prev == "LANE" and v == "GAP"]
    laps_auto = [round(b - a, 2) for a, b in zip(lap_ts, lap_ts[1:])]
    lap_marks = sorted(e["t"] for e in events if e["type"] == "marker" and is_lap(e["detail"]))
    laps_manual = [round(b - a, 2) for a, b in zip(lap_marks, lap_marks[1:])]
    safety_items = [(t - t0, v) for t, v in data.get(T_SAFETY, [])] if data else [(r["t"], r.get("safety")) for r in rows]
    safety_segs = [s for s in segments(safety_items, last_t) if s[2] not in ("OK", None)] if safety_items else []
    lim_counter = Counter(r.get("speed_limiter") for r in rows
                          if r.get("speed_limiter") and isinstance(r.get(vkey), (int, float)) and r[vkey] > 0.1)

    # ---------- 재연 ----------
    replay_md = None
    if data:
        replay_md = mode_replay_report(data, mp, mp_assumed, mode_items, t0, last_t, args.whatif)
        (out / "mode_replay.md").write_text(replay_md, encoding="utf-8")

    # ---------- 파일 쓰기 ----------
    cols = TS_COLS if src == "bag" else ["t"] + [c for c in rows[0].keys() if c != "t"]
    with open(out / "timeseries.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=cols, extrasaction="ignore")
        w.writeheader()
        w.writerows(rows)
    with open(out / "events.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=["t", "source", "type", "detail"])
        w.writeheader()
        w.writerows(events)
    if meta.get("params_yaml"):
        (out / "params.yaml").write_text(meta["params_yaml"], encoding="utf-8")

    # ---------- 그림 ----------
    import importlib.util
    have_mpl = importlib.util.find_spec("matplotlib") is not None
    if not have_mpl:
        notes.append("matplotlib 이 없어 그림을 만들지 않았습니다: pip install matplotlib")
    snaps = []
    if have_mpl:
        plot_overview(rows, events, out / "plots" / "overview.png", mp)
        plot_trajectory(rows, events, out / "plots" / "trajectory.png")
        if data and (T_SCAN in data or T_ACTIVE in data):
            prio = {"safety": 0, "stop": 1, "marker": 2, "dropout": 3, "mode": 4, "param_change": 5}
            cand = sorted([e for e in events if e["type"] in prio and first_t + 0.3 < e["t"] < last_t - 0.3],
                          key=lambda e: (prio[e["type"]], e["t"]))
            chosen, used = [], []
            for e in cand:
                if all(abs(e["t"] - u) > 1.0 for u in used):
                    chosen.append(e)
                    used.append(e["t"])
                if len(chosen) >= args.max_snapshots:
                    break
            chosen.sort(key=lambda e: e["t"])
            times = [t0 + e["t"] for e in chosen]
            imgs = grab_images(run["bag"], image_conns, times) if image_conns else {}
            for i, e in enumerate(chosen):
                name = f"{i + 1:02d}_t{e['t']:07.2f}_{e['type']}.png"
                plot_snapshot(out / "snapshots" / name, t0 + e["t"], t0, f"t={e['t']:.2f}s {e['type']}: {e['detail'][:60]}",
                              data, rows, imgs.get(i), args.laser_x, mp)
                dbg, _ = Series(data.get(T_DBG, [])).at(t0 + e["t"], 0.5)
                snaps.append({"file": name, "t": e["t"], "type": e["type"], "detail": e["detail"],
                              "debug": (dbg or "")[:400]})
            with open(out / "snapshots" / "index.md", "w", encoding="utf-8") as f:
                f.write("# 스냅샷 목록\n\n왼쪽: 위에서 본 라이다(회색)·플래너가 본 거리(주황)·계획점(보라=lane, 청록=gap, "
                        "초록 굵은 선=active)·목표점(빨간 별). 차량은 원점, 위쪽이 전방.\n"
                        f"라이다 점은 base_link 기준 x={args.laser_x} m 만큼 옮겨 그렸음 ({laser_src}). "
                        "계획점·목표점은 메시지에 담긴 base_link 좌표 그대로.\n\n")
                for s in snaps:
                    f.write(f"## {s['file']}\n- t={s['t']}s, {s['type']}: {s['detail']}\n")
                    if s["debug"]:
                        f.write(f"- /gap_planner/debug: `{s['debug']}`\n")
                    f.write("\n")

    # ---------- summary.md ----------
    git = meta.get("git", {})
    L = []
    name = run["dir"].parent.name if run["dir"].name == "bag" else run["dir"].name
    L.append(f"# 주행 분석 리포트 — {meta.get('label', name)}\n")
    L.append(f"- run: `{run['dir'].name}` · 시작 {meta.get('start_time', '—')} · 길이 {fmt(last_t - first_t, 1)} s · 데이터 출처: {src}")
    L.append(f"- 목적·메모: {meta.get('notes') or '—'}")
    if git.get("error"):
        L.append(f"- git: 정보 없음 — {git['error']}")
    elif git:
        dirty = git.get("dirty_files", [])
        L.append(f"- git: `{git.get('branch', '?')}` @ `{git.get('commit', '?')}`"
                 + (f" · **커밋 안 된 파일 {len(dirty)}개** (이 주행 코드는 커밋과 다를 수 있음): {', '.join(dirty[:8])}"
                    if dirty else " · 작업 트리 깨끗함"))
    if meta.get("devkit_mode") == "mock":
        L.append("- **주의: devkit mock 모드 기록 (가짜 데이터)**")
    if meta.get("params_missing"):
        L.append(f"- 노드에 없던 파라미터 {len(meta['params_missing'])}개 (노드 버전이 다름): "
                 + ", ".join(meta["params_missing"][:10]))
    if meta.get("pending_params"):
        L.append(f"- 재시작 대기(YAML 에만 있고 노드엔 미반영) 값: {meta['pending_params']}")
    for n in notes:
        L.append(f"- ⚠ {n}")
    L.append(f"- 리포트 생성 {time.strftime('%Y-%m-%d %H:%M:%S')} ({time.time() - t_start:.1f}s)\n")

    L.append("## 핵심 지표\n")
    kpi = [
        ("자동 랩 (LANE→GAP 간격)", ", ".join(f"{x:.2f}s" for x in laps_auto) or "—"),
        ("수동 랩 (🏁 마커 간격)", ", ".join(f"{x:.2f}s" for x in laps_manual) or "—"),
        (f"평균 속도 (움직일 때, {vkey})", fmt(sum(moving) / len(moving) if moving else None, 2, " m/s")),
        ("최고 속도", fmt(max(vs) if vs else None, 2, " m/s")),
        ("모드 시간", ", ".join(f"{k} {v}s" for k, v in (ms_actual["time"].items() if ms_actual else [])) or "—"),
        ("모드 전환", f"L→G {ms_actual['L→G']}, G→L {ms_actual['G→L']}, →SAFE {ms_actual['→SAFE']}, "
                   f"1초 미만 깜빡임 {ms_actual['short']}" if ms_actual else "—"),
        ("안전 개입 (OK 아닌 구간)", f"{len(safety_segs)}회, 합계 {sum(b - a for a, b, _ in safety_segs):.1f}s · "
                              + ", ".join(f"{k} {v}" for k, v in Counter(s[2] for s in safety_segs).items())
         if safety_segs else "0회"),
        ("정지 구간 (0.5s 이상)", f"{len(stop_rows)}회"),
        ("토픽 끊김", f"{len(drops)}회" if stats else "bag 없음"),
    ]
    L.append(md_table([{"k": a, "v": b} for a, b in kpi], ["k", "v"], ["항목", "값"]))

    if stop_rows:
        L.append("\n## 정지 구간과 추정 원인\n")
        L.append(md_table(stop_rows, ["t", "dur", "reason", "mode", "limiter"],
                          ["t[s]", "길이[s]", "추정 원인", "mode", "속도 제한 요인"]))
    if safety_segs:
        L.append("\n## 안전 개입 상세\n")
        srows = []
        for a, b, s in safety_segs:
            r = row_at(rows, a - 0.1)
            srows.append({"t": round(a, 2), "dur": round(b - a, 2), "status": s, "v": r.get("odom_v"),
                          "front": r.get("scan_front"), "mode": r.get("mode"), "steer": r.get("cmd_steer")})
        L.append(md_table(srows, ["t", "dur", "status", "v", "front", "mode", "steer"],
                          ["t[s]", "길이[s]", "상태", "직전 속도", "정면 최소[m]", "mode", "조향"], limit=40))
        L.append("\n> AEB 가 '정면이 충분히 먼데' 났다면 커브 입구 오작동(TTC 가 조향을 고려하지 않음) 가능성 — "
                 "steer 가 큰 상태에서 났는지 확인.\n")

    if ms_actual and ms_actual["segs"]:
        L.append("\n## 모드 구간\n")
        mrows = []
        for a, b, m in ms_actual["segs"]:
            r = row_at(rows, a + 0.05)
            mrows.append({"t": round(a, 2), "dur": round(b - a, 2), "mode": m, "lc": r.get("lane_conf"),
                          "gc": r.get("gap_conf"), "short": "⚠ 짧음" if b - a < 1.0 else ""})
        L.append(md_table(mrows, ["t", "dur", "mode", "lc", "gc", "short"],
                          ["시작 t[s]", "길이[s]", "mode", "진입 시 lane_conf", "진입 시 gap_conf", ""], limit=40))
        L.append(f"\n임계값: lane_conf_high={mp['lane_conf_high']}, lane_conf_low={mp['lane_conf_low']}, "
                 f"gap_conf_high={mp['gap_conf_high']}, gap_conf_low={mp['gap_conf_low']}, "
                 f"confirm_frames={mp['confirm_frames']}, force_mode={mp['force_mode']}"
                 + (f" (기본값 가정: {', '.join(mp_assumed)})" if mp_assumed else "") + "\n")
        if replay_md:
            L.append("상태머신 재연과 what-if 는 `mode_replay.md` 참고.\n")

    if lim_counter:
        L.append("\n## 속도 제한 요인 (움직이는 동안 10 Hz 샘플 비율)\n")
        tot = sum(lim_counter.values())
        L.append(md_table([{"k": k, "n": v, "p": f"{100 * v / tot:.0f}%"} for k, v in lim_counter.most_common()],
                          ["k", "n", "p"], ["요인", "샘플", "비율"]))
        L.append("\n- v_max: tracker 의 lane./gap.v_max · plan_speed_limit: 플래너가 준 상한 · transition_hold: 전환 직후 감속"
                 "\n- curvature: √(a_lat_max/|곡률|) · free_distance: 정면 여유거리 제동 · accel_ramp: max_accel 로 가속 중"
                 "\n- +safety_clip: safety_filter 가 tracker 명령을 줄임 · plan_stale/mode_SAFE: 계획 없음\n"
                 "\n_추정 방법: 시작 시점 파라미터와 /tracker/target 으로 compute_speed 를 다시 계산 (실행 중 파라미터를 바꿨다면 그 뒤는 부정확)._\n")

    if stats:
        L.append("\n## 토픽 수신 상태\n")
        L.append(md_table(topic_table(stats, min(all_times), max(all_times)), ["topic", "type", "count", "hz", "p99_gap", "max_gap"],
                          ["토픽", "타입", "개수", "평균 Hz", "p99 간격[s]", "최대 간격[s]"]))
        if drops:
            L.append("\n**끊김 (평소 간격의 5배 이상이고 0.25 s 이상):**\n")
            L.append(md_table(drops, ["t", "topic", "gap_s", "normal_s"], ["t[s]", "토픽", "끊긴 시간[s]", "평소[s]"], limit=30))

    logs = data.get(T_ROSOUT, []) if data else []
    if logs:
        agg = {}
        for t, l in logs:
            if l["level"] in ("WARN", "ERROR", "FATAL"):
                k = (l["level"], l["name"], norm_msg(l["msg"]))
                a = agg.setdefault(k, {"level": l["level"], "node": l["name"], "msg": l["msg"][:160], "n": 0,
                                       "first": round(t - t0, 2), "last": 0})
                a["n"] += 1
                a["last"] = round(t - t0, 2)
        if agg:
            L.append("\n## /rosout 경고·오류 (같은 문장은 묶음)\n")
            L.append(md_table(sorted(agg.values(), key=lambda a: -a["n"]), ["level", "node", "n", "first", "last", "msg"],
                              ["level", "node", "횟수", "처음 t", "마지막 t", "메시지(예)"], limit=30))

    ch = [e for e in events if e["type"] == "param_change"]
    if ch:
        L.append("\n## 주행 중 파라미터 변경\n")
        L.append(md_table(ch, ["t", "detail"], ["t[s]", "내용"], limit=40))

    L.append("\n## 이벤트 타임라인\n")
    L.append(md_table([e for e in events if e["type"] not in ("param_change",)], ["t", "type", "detail"],
                      ["t[s]", "종류", "내용"], limit=80))

    if params:
        L.append("\n## 주행 시작 시점 파라미터 (devkit 허용 목록 범위)\n")
        L.append("```yaml\n" + (meta.get("params_yaml") or json.dumps(params, ensure_ascii=False, indent=1)) + "\n```\n")

    L.append("\n## 파일과 열 설명\n")
    L.append("- `timeseries.csv`: 10 Hz, 빈칸 = 그 시점에 신선한 값 없음\n")
    L.append(md_table([{"c": k, "d": v} for k, v in COL_GUIDE.items()], ["c", "d"], ["열", "의미"]))
    L.append("- `events.csv`: source = devkit(웹 기록) / bag(토픽 변화) / analysis(이 스크립트가 찾음)")
    L.append("- `plots/overview.png`, `plots/trajectory.png`, `snapshots/*.png` (+ `snapshots/index.md`)")
    L.append(f"- 스냅샷 {len(snaps)}장" + ("" if snaps else " (bag 이 없거나 /scan·/plan/active 미녹화)") + "\n")
    L.append(SYSTEM_CONTEXT)
    L.append(QUESTIONS)
    (out / "summary.md").write_text("\n".join(L), encoding="utf-8")

    if (run["dir"] / "meta.json").exists():
        shutil.copy(run["dir"] / "meta.json", out / "meta.json")

    if args.zip:
        zp = run["dir"] / f"ai_report_{time.strftime('%Y%m%d_%H%M%S')}.zip"
        with zipfile.ZipFile(zp, "w", zipfile.ZIP_DEFLATED) as z:
            for f in sorted(out.rglob("*")):
                if f.is_file():
                    z.write(f, f"{run['dir'].name}/{f.relative_to(out)}")
        print(f"[report] {out}")
        print(zp)
    else:
        print(out)


def mode_replay_report(data, mp, assumed, actual_items, t0, t_end_rel, whatifs):
    t_end = t0 + t_end_rel
    L = ["# mode_manager 재연 · what-if\n",
         "녹화된 /plan/lane · /plan/gap 의 수신 시각·header stamp·confidence 를 `mode_core.hpp` + `plan_receipt.hpp` 와 같은 로직(Python 이식)에 다시 넣어 본 결과.",
         "실제 /mode 와 '현재 파라미터 재연'이 거의 같으면 이식이 맞다는 뜻이고, 그 위에서 파라미터만 바꿔 본 것이 what-if 다.",
         "주의: 실행 중 파라미터를 바꿨다면 재연은 시작 시점 값만 쓴다. 차가 다르게 움직였을 효과(피드백)는 반영되지 않는다.\n"]
    if assumed:
        L.append(f"- 기본값 가정: {', '.join(assumed)} (meta.json 에 없음)\n")
    act = Series(actual_items)
    init = None
    first_rx = min([t for t, _ in data.get(T_LANE, [])[:1] + data.get(T_GAP, [])[:1]], default=None)
    if first_rx is not None:
        init, _ = act.at(first_rx - t0 + 0.05, 1.0)
    init = init or "SAFE"
    L.append(f"- 재연 시작 모드: {init} (녹화 시작 시점의 실제 /mode. 노드는 녹화 전부터 돌고 있었으므로)\n")
    base = replay_modes(data, mp, t_end, init)
    if base is None:
        L.append("/plan/lane, /plan/gap 이 bag 에 없어 재연할 수 없습니다.\n")
        return "\n".join(L)
    agree = n = 0
    for t, m in base:
        a, _ = act.at(t - t0, 0.5)
        if a is not None:
            n += 1
            agree += (a == m)
    L.append(f"- 실제 /mode 와 재연 일치율: **{100 * agree / n:.1f}%** ({n} 틱 비교)" if n else "- 실제 /mode 가 없어 일치율 계산 불가")
    L.append("  (95% 미만이면 rate_hz·plan_timeout 이 기본값과 다르거나 노드 버전이 다를 수 있음)\n")
    scen = [("실제 /mode", None), ("재연: 현재 파라미터", {})]
    for cf in sorted({2, 10, 20} - {mp["confirm_frames"]}):
        scen.append((f"confirm_frames={cf}", {"confirm_frames": cf}))
    for w in whatifs or []:
        kv = {}
        for part in w.split(","):
            k, _, v = part.partition("=")
            k = k.strip()
            if k not in MODE_DEFAULTS:
                raise SystemExit(f"[ERR] --whatif 키는 {list(MODE_DEFAULTS)} 중 하나: {k}")
            kv[k] = v.strip() if k == "force_mode" else (int(v) if k == "confirm_frames" else float(v))
        scen.append(("what-if: " + w, kv))
    rows = []
    for name, ov in scen:
        if ov is None:
            st = mode_stats(actual_items, t_end_rel)
        else:
            p = dict(mp)
            p.update(ov)
            seq = replay_modes(data, p, t_end, init)
            st = mode_stats([(t - t0, m) for t, m in seq], t_end_rel)
        rows.append({"s": name, "lg": st["L→G"], "gl": st["G→L"], "safe": st["→SAFE"], "short": st["short"],
                     "time": ", ".join(f"{k} {v}s" for k, v in sorted(st["time"].items())),
                     "first": next((round(a, 2) for a, b, m in st["segs"] if m == "GAP"), None)})
    L.append(md_table(rows, ["s", "lg", "gl", "safe", "short", "first", "time"],
                      ["시나리오", "L→G", "G→L", "→SAFE", "1초 미만 구간", "첫 GAP 진입 t[s]", "모드별 시간"]))
    L.append("\n읽는 법: '1초 미만 구간'이 많으면 전환이 깜빡인다 → confirm_frames ↑ 또는 high/low 간격 ↑. "
             "'첫 GAP 진입'이 늦어지면 통로 진입 판단이 늦다는 뜻 (그만큼 차선 모드로 통로에 들어감).\n")
    L.append("what-if 추가 예: `python3 run_report.py <run> --whatif confirm_frames=8 --whatif lane_conf_low=0.2,gap_conf_high=0.5`\n")
    return "\n".join(L)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("path", help="devkit run 폴더 또는 rosbag2 폴더")
    ap.add_argument("--out", help="출력 폴더 (기본: <path>/ai_report)")
    ap.add_argument("--zip", action="store_true", help="zip 으로 묶고 마지막 줄에 경로 출력")
    ap.add_argument("--whatif", action="append", help="mode_manager what-if, 예: confirm_frames=10 또는 a=1,b=2")
    ap.add_argument("--max-snapshots", type=int, default=25)
    ap.add_argument("--laser-x", type=float, default=None,
                    help="base_link→laser x 오프셋 [m] (그림용). 기본: 레포 race_params.yaml 의 laser_x_offset")
    ap.add_argument("--no-images", action="store_true", help="카메라/BEV 프레임을 스냅샷에 넣지 않음")
    build(ap.parse_args())


if __name__ == "__main__":
    main()
