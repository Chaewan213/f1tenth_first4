#!/usr/bin/env python3
"""devkit 자체 시험 (ROS 불필요): 합성 bag 으로 run_report 를 돌리고, schema 가 레포 YAML 과 맞는지 확인한다.

  python3 tools/devkit/selftest.py          # 통과하면 마지막 줄 "selftest: all passed"
"""
import json
import math
import re
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from run_report import make_typestore  # noqa: E402
from rosbags.rosbag2 import Writer  # noqa: E402
from schema import FIELDS, validate_changes  # noqa: E402


def make_synth(out):
    out = Path(out); out.mkdir(parents=True)
    ts = make_typestore()
    T0 = 1765180000.0
    M = ts.types
    Header = M['std_msgs/msg/Header']; Time = M['builtin_interfaces/msg/Time']
    def hdr(t, frame='base_link'):
        return Header(stamp=Time(sec=int(t), nanosec=int((t % 1) * 1e9)), frame_id=frame)
    Point = M['geometry_msgs/msg/Point']; Quat = M['geometry_msgs/msg/Quaternion']
    Pose = M['geometry_msgs/msg/Pose']; PwC = M['geometry_msgs/msg/PoseWithCovariance']
    Vec = M['geometry_msgs/msg/Vector3']; Tw = M['geometry_msgs/msg/Twist']; TwC = M['geometry_msgs/msg/TwistWithCovariance']
    Odom = M['nav_msgs/msg/Odometry']; String = M['std_msgs/msg/String']
    LP = M['race_msgs/msg/LocalPlan']; AD = M['ackermann_msgs/msg/AckermannDrive']; ADS = M['ackermann_msgs/msg/AckermannDriveStamped']
    Scan = M['sensor_msgs/msg/LaserScan']; PS = M['geometry_msgs/msg/PointStamped']; Log = M['rcl_interfaces/msg/Log']
    Img = M['sensor_msgs/msg/Image']

    DUR = 30.0
    def mode_at(t):          # 실제 모드 (재연과 맞도록 계산된 경계 근처)
        return 'LANE' if t < 8.6 else 'GAP'
    def safety_at(t):
        return 'AEB' if 14.0 <= t < 15.2 else 'OK'
    def speed_at(t):
        if t < 0.8: return 0.0
        if 14.0 <= t < 15.6: return 0.0
        if 8.6 <= t < 9.1: return 0.8
        return 1.2 if t < 8.6 else 1.6

    with Writer(out / 'bag', version=8) as w:
        c = {}
        for tp, mt in [('/scan','sensor_msgs/msg/LaserScan'),('/odom','nav_msgs/msg/Odometry'),('/drive','ackermann_msgs/msg/AckermannDriveStamped'),
                       ('/drive_raw','ackermann_msgs/msg/AckermannDriveStamped'),('/plan/lane','race_msgs/msg/LocalPlan'),('/plan/gap','race_msgs/msg/LocalPlan'),
                       ('/plan/active','race_msgs/msg/LocalPlan'),('/mode','std_msgs/msg/String'),('/safety/status','std_msgs/msg/String'),
                       ('/tracker/target','geometry_msgs/msg/PointStamped'),('/devkit/marker','std_msgs/msg/String'),('/rosout','rcl_interfaces/msg/Log'),
                       ('/gap_planner/debug','std_msgs/msg/String'),('/lane/debug_bev','sensor_msgs/msg/Image')]:
            c[tp] = w.add_connection(tp, mt, typestore=ts)
        def put(tp, t, msg):
            w.write(c[tp], int((T0 + t) * 1e9), ts.serialize_cdr(msg, c[tp].msgtype))
        x = y = yaw = 0.0
        t = 0.0; dt = 0.02; i = 0
        while t < DUR:
            v = speed_at(t); steer = 0.15 * math.sin(t / 2.0)
            x += v * math.cos(yaw) * dt; y += v * math.sin(yaw) * dt; yaw += v / 0.33 * math.tan(steer) * dt
            if i % 1 == 0:   # 50 Hz
                put('/odom', t, Odom(header=hdr(t,'odom'), child_frame_id='base_link',
                    pose=PwC(pose=Pose(position=Point(x=x,y=y,z=0.0), orientation=Quat(x=0.0,y=0.0,z=math.sin(yaw/2),w=math.cos(yaw/2))), covariance=np.zeros(36)),
                    twist=TwC(twist=Tw(linear=Vec(x=v,y=0.0,z=0.0), angular=Vec(x=0.0,y=0.0,z=0.0)), covariance=np.zeros(36))))
                m = mode_at(t)
                put('/mode', t, String(data=m))
                put('/safety/status', t, String(data=safety_at(t)))
                raw = 1.2 if m == 'LANE' else (0.8 if t < 9.1 else 1.6)
                if t < 0.8: raw = 0.0
                put('/drive_raw', t, ADS(header=hdr(t), drive=AD(steering_angle=steer, steering_angle_velocity=0.0, speed=raw, acceleration=0.0, jerk=0.0)))
                put('/drive', t, ADS(header=hdr(t), drive=AD(steering_angle=steer, steering_angle_velocity=0.0, speed=0.0 if safety_at(t)!='OK' else raw, acceleration=0.0, jerk=0.0)))
                put('/tracker/target', t, PS(header=hdr(t), point=Point(x=0.8, y=steer*0.5, z=0.0)))
            if i % 5 == 0 and not (17.0 <= t < 17.6):   # 10 Hz scan, 17~17.6 s 끊김
                n = 541; ang = np.linspace(-2.356, 2.356, n)
                r = np.full(n, 6.0, dtype=np.float32)
                if t >= 8.0:   # 통로 벽: 좌우 0.55 m
                    with np.errstate(divide='ignore'):
                        side = 0.55 / np.abs(np.sin(ang))
                    r = np.minimum(r, side).astype(np.float32)
                if 13.0 <= t < 15.5:  # 장애물이 다가옴
                    d = max(0.25, 1.6 - (t - 13.0) * 1.0)
                    r[(np.abs(ang) < 0.15)] = d
                put('/scan', t, Scan(header=hdr(t,'laser'), angle_min=-2.356, angle_max=2.356, angle_increment=float(ang[1]-ang[0]),
                    time_increment=0.0, scan_time=0.1, range_min=0.05, range_max=12.0, ranges=r, intensities=np.zeros(0, dtype=np.float32)))
                gc = 1.0 if t >= 7.0 else 0.0
                pts = [Point(x=0.3*k, y=0.02*k, z=0.0) for k in range(1, 9)]
                gplan = LP(header=hdr(t), points=pts, speed_limit=1.6, free_distance=(0.4 if 13.0<=t<15.5 else 3.0), confidence=gc, source=1)
                put('/plan/gap', t, gplan)
                put('/gap_planner/debug', t, String(data=json.dumps({"mode":"WF" if t<13 else "FTG","gap":[100,300]})))
            if i % 3 == 0 and t < 10.0:   # ~16 Hz lane, 10 s 이후 차선 끊김
                lc = 0.8 if t < 8.2 else 0.15
                pts = [Point(x=0.25*k, y=0.0, z=0.0) for k in range(1, 8)]
                put('/plan/lane', t, LP(header=hdr(t), points=pts, speed_limit=1.2, free_distance=-1.0, confidence=lc, source=0))
            if i % 1 == 0:
                m = mode_at(t)
                sl = 1.2 if m == 'LANE' else (0.8 if t < 9.1 else 1.6)
                src = 0 if m == 'LANE' else 1
                put('/plan/active', t, LP(header=hdr(t), points=[Point(x=0.3*k, y=0.0, z=0.0) for k in range(1,8)], speed_limit=sl,
                    free_distance=(-1.0 if src==0 else (0.4 if 13.0<=t<15.5 else 3.0)), confidence=0.8, source=src))
            if i % 10 == 0:
                img = np.zeros((120, 160, 3), np.uint8); img[:, 40:44] = 255; img[:, 116:120] = 255; img[:int((t%1)*120), 0:10, 2] = 200
                put('/lane/debug_bev', t, Img(header=hdr(t), height=120, width=160, encoding='bgr8', is_bigendian=0, step=480, data=img.reshape(-1)))
            t = round(t + dt, 4); i += 1
        for tt, lvl, name, msg in [(8.62, 20, 'mode_manager', 'mode -> GAP (lane_conf=0.15 fresh=1, gap_conf=1.00 fresh=1, L->G=1, G->L=0)'),
                                   (14.0, 30, 'safety_filter', 'AEB engaged: ttc=0.31 s'), (14.5, 30, 'safety_filter', 'AEB engaged: ttc=0.12 s'),
                                   (17.3, 30, 'gap_planner', 'scan timeout 0.30 s'), (15.2, 20, 'safety_filter', 'safety: OK')]:
            put('/rosout', tt, Log(stamp=Time(sec=int(T0+tt), nanosec=0), level=lvl, name=name, msg=msg, file='', function='', line=0))
        for tt, tag, text in [(6.0,'lap','manual lap'), (14.1,'crash','박스 앞에서 멈춤'), (25.0,'wobble','직선 흔들림')]:
            put('/devkit/marker', tt, String(data=json.dumps({"tag":tag,"text":text,"t":T0+tt}, ensure_ascii=False)))

    meta = {"label":"synth_gap","notes":"합성 시험: 통로 진입 + 박스 AEB","preset":"light","topics":[],"start_time":"2026-12-08 15:00:00",
            "start_unix":T0, "git":{"commit":"d7447ff","branch":"feat/devkit","dirty_files":["tools/devkit/core.py"]},
            "params":{"/mode_manager:lane_conf_high":0.6,"/mode_manager:lane_conf_low":0.3,"/mode_manager:gap_conf_high":0.75,"/mode_manager:gap_conf_low":0.25,
                      "/mode_manager:confirm_frames":5,"/mode_manager:force_mode":"AUTO","/tracker:lane.v_max":1.2,"/tracker:gap.v_max":1.6,
                      "/tracker:a_lat_max":3.0,"/tracker:a_brake":3.0,"/tracker:stop_margin":0.3,"/tracker:max_accel":2.0},
            "params_yaml":"tracker:\n  ros__parameters:\n    gap:\n      v_max: 1.6\n","params_missing":[], "pending_params":{}, "devkit_mode":"ros",
            "duration_s": DUR, "laps":{"auto_laps":[]}}
    (out/'meta.json').write_text(json.dumps(meta, ensure_ascii=False, indent=1), encoding='utf-8')
    ev = [{"t":T0+0.01,"rel":0.01,"type":"record_start","detail":{"label":"synth_gap"}},
          {"t":T0+20.0,"rel":20.0,"type":"param_change","detail":{"id":"/tracker:gap.v_max","old":1.6,"new":1.8,"ok":True}},
          {"t":T0+6.0,"rel":6.0,"type":"marker","detail":{"tag":"lap","text":"manual lap"}},
          {"t":T0+14.1,"rel":14.1,"type":"marker","detail":{"tag":"crash","text":"박스 앞에서 멈춤"}},
          {"t":T0+25.0,"rel":25.0,"type":"marker","detail":{"tag":"wobble","text":"직선 흔들림"}}]
    (out/'events.jsonl').write_text("\n".join(json.dumps(e, ensure_ascii=False) for e in ev)+"\n", encoding='utf-8')
    return out


def check_schema():
    yml = HERE.parent.parent / "race_bringup" / "config" / "race_params.yaml"
    text = yml.read_text(encoding="utf-8")
    bad = []
    for f in FIELDS:
        if f["type"] not in ("float", "int"):
            continue
        key = f["key"].split(".")[-1]
        # 노드 블록 안에서 키 값을 찾는다 (점 키는 하위 블록)
        node = f["node"].lstrip("/")
        blk = re.search(rf"^{node}:\n(.*?)(?=^\S)", text + "\nEND:\n", re.M | re.S)
        if not blk:
            continue
        sub = blk.group(1)
        if "." in f["key"]:
            pre = f["key"].split(".")[0]
            m2 = re.search(rf"^\s+{pre}:\n((?:\s{{6,}}.*\n)+)", sub, re.M)
            sub = m2.group(1) if m2 else ""
        m = re.search(rf"^\s+{re.escape(key)}:\s*([-+0-9.eE]+)", sub, re.M)
        if m and not (f["min"] <= float(m.group(1)) <= f["max"]):
            bad.append(f"{f['id']}={m.group(1)} (허용 {f['min']}~{f['max']})")
    assert not bad, "race_params.yaml 값이 schema 범위 밖: " + ", ".join(bad)
    try:
        validate_changes({}, {"/tracker:gap.lookahead_min": 1.9, "/tracker:gap.lookahead_max": 1.5})
        raise AssertionError("조합 검사가 동작하지 않음")
    except ValueError:
        pass
    try:
        validate_changes({}, {"/safety_filter:enable_aeb": False})
        raise AssertionError("허용 목록 밖 파라미터가 통과함")
    except ValueError:
        pass
    print("schema: ok")


def main():
    check_schema()
    with tempfile.TemporaryDirectory() as td:
        run = make_synth(Path(td) / "synth_run")
        out = subprocess.run([sys.executable, str(HERE / "run_report.py"), str(run), "--zip",
                              "--whatif", "confirm_frames=10"], capture_output=True, text=True)
        assert out.returncode == 0, out.stderr
        zp = Path(out.stdout.strip().splitlines()[-1])
        assert zp.exists(), zp
        rep = run / "ai_report"
        s = (rep / "summary.md").read_text(encoding="utf-8")
        assert "safety_filter 가 막음: AEB" in s, "AEB 정지 원인을 못 찾음"
        assert "/scan" in s and "끊김" in s, "scan 끊김을 못 찾음"
        r = (rep / "mode_replay.md").read_text(encoding="utf-8")
        m = re.search(r"일치율: \*\*([0-9.]+)%", r)
        assert m and float(m.group(1)) > 90.0, "mode 재연 일치율이 낮음"
        assert len(list((rep / "snapshots").glob("*.png"))) >= 3, "스냅샷 부족"
        cmp = subprocess.run([sys.executable, str(HERE / "compare_runs.py"), str(run), str(run)],
                             capture_output=True, text=True)
        assert cmp.returncode == 0 and "run 비교" in cmp.stdout, cmp.stderr
        print("report: ok")
    print("selftest: all passed")


if __name__ == "__main__":
    main()
