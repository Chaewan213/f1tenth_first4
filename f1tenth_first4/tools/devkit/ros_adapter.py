"""실제 ROS 2 연결 (rclpy). 템플릿 ros_backend.py 의 서비스 호출 방식을 노드 여러 개로 넓혔다.

- 파라미터: 노드마다 GetParameters / SetParameters 서비스 (bool·int·float·string)
- 반영 확인: /rosout 에서 그 노드의 "param updated: <이름>" 로그가 1초 안에 오는지
- 텔레메트리: /mode /safety/status /drive /drive_raw /odom /plan/* /tracker/target /scan (+ 배터리)
  메시지 패키지가 없으면 그 토픽만 건너뛴다 (예: race_msgs 를 source 안 했으면 /plan/* 없음)
- 녹화: `ros2 bag record` 프로세스를 띄우고, 멈출 때 SIGINT 로 정상 종료시킨다
"""

import math
import os
import signal
import subprocess
import threading
import time
from collections import deque
from pathlib import Path

LOG_LEVEL = {10: "DEBUG", 20: "INFO", 30: "WARN", 40: "ERROR", 50: "FATAL"}


class RosAdapter:
    mode = "ros2"

    def __init__(self, config):
        import rclpy
        from rclpy.executors import MultiThreadedExecutor
        from rclpy.node import Node
        from rcl_interfaces.srv import GetParameters, SetParameters

        self._rclpy = rclpy
        self._Get, self._Set = GetParameters, SetParameters
        self.cfg = config
        if not rclpy.ok():
            rclpy.init(args=None)
        self.node = Node("devkit_web")
        self._clients = {}
        self._lock = threading.Lock()
        self.tel = {}
        self._arrivals = {}            # topic -> deque of monotonic times
        self.logs = deque(maxlen=300)  # dict(time, node, level, msg, mono)
        self._marker_pub = None
        self._setup_topics()

        self._exec = MultiThreadedExecutor(num_threads=2)
        self._exec.add_node(self.node)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._spin, daemon=True)
        self._thread.start()

    # ---------- 공통 ----------
    def _spin(self):
        while not self._stop.is_set() and self._rclpy.ok():
            try:
                self._exec.spin_once(timeout_sec=0.1)
            except Exception:
                time.sleep(0.05)

    def _arrive(self, topic):
        dq = self._arrivals.setdefault(topic, deque(maxlen=400))
        dq.append(time.monotonic())

    def _rate(self, topic, window=2.0):
        dq = self._arrivals.get(topic)
        if not dq:
            return 0.0
        now = time.monotonic()
        recent = [t for t in dq if now - t <= window]
        if len(recent) < 2:
            return 0.0
        span = max(now - recent[0], 1e-3)
        return (len(recent) - 1) / span if now - recent[-1] < 1.0 else 0.0

    def _sub(self, msg_import, topic, cb, qos=10):
        try:
            mod, name = msg_import
            cls = getattr(__import__(mod, fromlist=[name]), name)
        except Exception:
            return False

        def wrapped(m, _t=topic):
            self._arrive(_t)
            try:
                cb(m)
            except Exception:
                pass
        self.node.create_subscription(cls, topic, wrapped, qos)
        return True

    def _setup_topics(self):
        from rclpy.qos import qos_profile_sensor_data
        from std_msgs.msg import String
        t = self.tel
        self._sub(("std_msgs.msg", "String"), "/mode", lambda m: t.__setitem__("mode", m.data))
        self._sub(("std_msgs.msg", "String"), "/safety/status", lambda m: t.__setitem__("safety", m.data))

        def on_drive(m, pre):
            t[pre + "speed"] = float(m.drive.speed)
            t[pre + "steer"] = float(m.drive.steering_angle)
        self._sub(("ackermann_msgs.msg", "AckermannDriveStamped"), "/drive", lambda m: on_drive(m, "cmd_"))
        self._sub(("ackermann_msgs.msg", "AckermannDriveStamped"), "/drive_raw", lambda m: on_drive(m, "raw_"))
        self._sub(("nav_msgs.msg", "Odometry"), "/odom",
                  lambda m: t.__setitem__("odom_v", float(m.twist.twist.linear.x)))

        def on_plan(m, pre):
            t[pre + "_conf"] = float(m.confidence)
            t[pre + "_n"] = len(m.points)
            t[pre + "_speed_limit"] = float(m.speed_limit)
        self._sub(("race_msgs.msg", "LocalPlan"), "/plan/lane", lambda m: on_plan(m, "lane"))
        self._sub(("race_msgs.msg", "LocalPlan"), "/plan/gap", lambda m: on_plan(m, "gap"))
        self._sub(("race_msgs.msg", "LocalPlan"), "/plan/active",
                  lambda m: t.__setitem__("active_src", "LANE" if m.source == 0 else "GAP"))

        def on_target(m):
            t["target_x"], t["target_y"] = float(m.point.x), float(m.point.y)
        self._sub(("geometry_msgs.msg", "PointStamped"), "/tracker/target", on_target)

        def on_scan(m):
            front, left, right = math.inf, math.inf, math.inf
            a = m.angle_min
            for r in m.ranges:
                if math.isfinite(r) and r > 0.05:
                    d = math.degrees(a)
                    if -15.0 <= d <= 15.0:
                        front = min(front, r)
                    elif 60.0 <= d <= 120.0:
                        left = min(left, r)
                    elif -120.0 <= d <= -60.0:
                        right = min(right, r)
                a += m.angle_increment
            t["scan_front"] = front if math.isfinite(front) else None
            t["scan_left"] = left if math.isfinite(left) else None
            t["scan_right"] = right if math.isfinite(right) else None
        self._sub(("sensor_msgs.msg", "LaserScan"), "/scan", on_scan, qos_profile_sensor_data)

        def on_log(m):
            self.logs.append({"time": time.strftime("%H:%M:%S"), "node": m.name,
                              "level": LOG_LEVEL.get(int(m.level), str(m.level)), "msg": m.msg,
                              "mono": time.monotonic()})
        self._sub(("rcl_interfaces.msg", "Log"), "/rosout", on_log, 100)

        bt = self.cfg.get("battery_topic")
        if bt:
            def on_vesc(m):
                v = float(m.state.voltage_input)
                if v > 0:
                    t["battery_v"] = v
            self._sub(("vesc_msgs.msg", "VescStateStamped"), bt, on_vesc)

        if self.cfg.get("monitor_camera"):
            try:
                from sensor_msgs.msg import Image
                cam = self.cfg.get("camera_topic", "/flir_camera/image_raw")
                # raw=True: 역직렬화 없이 도착만 센다 (1920x1200 영상 CPU 부담 줄이기)
                self.node.create_subscription(Image, cam, lambda _m: self._arrive(cam),
                                              qos_profile_sensor_data, raw=True)
            except Exception:
                pass
        self._marker_pub = self.node.create_publisher(String, "/devkit/marker", 10)

    # ---------- 파라미터 ----------
    def list_nodes(self):
        try:
            out = []
            for name, ns in self.node.get_node_names_and_namespaces():
                if name == "devkit_web":
                    continue
                out.append(("/" + name) if ns in ("/", "") else ns.rstrip("/") + "/" + name)
            return sorted(set(out))
        except Exception:
            return []

    def _client(self, node, kind):
        key = (node, kind)
        if key not in self._clients:
            srv = self._Get if kind == "get" else self._Set
            self._clients[key] = self.node.create_client(srv, f"{node}/{kind}_parameters")
        return self._clients[key]

    def _call(self, client, req, timeout=2.0):
        if not client.wait_for_service(timeout_sec=min(timeout, 1.0)):
            return None
        fut = client.call_async(req)
        end = time.monotonic() + timeout
        while not fut.done() and time.monotonic() < end:
            time.sleep(0.01)
        return fut.result() if fut.done() else None

    @staticmethod
    def _value(pv):
        from rcl_interfaces.msg import ParameterType as T
        return {T.PARAMETER_DOUBLE: lambda: float(pv.double_value),
                T.PARAMETER_INTEGER: lambda: int(pv.integer_value),
                T.PARAMETER_BOOL: lambda: bool(pv.bool_value),
                T.PARAMETER_STRING: lambda: str(pv.string_value)}.get(pv.type, lambda: None)()

    def get_params(self, node, keys):
        if node not in self.list_nodes():
            return False, {}, list(keys)
        req = self._Get.Request()
        req.names = list(keys)
        with self._lock:
            res = self._call(self._client(node, "get"), req, 1.5)
        if res is None:
            return False, {}, list(keys)
        vals, missing = {}, []
        for k, pv in zip(keys, res.values):
            v = self._value(pv)
            if v is None:
                missing.append(k)
            else:
                vals[k] = v
        return True, vals, missing

    def set_params(self, node, kv):
        from rcl_interfaces.msg import Parameter, ParameterType as T, ParameterValue
        req = self._Set.Request()
        for k, v in kv.items():
            pv = ParameterValue()
            if isinstance(v, bool):
                pv.type, pv.bool_value = T.PARAMETER_BOOL, v
            elif isinstance(v, int):
                pv.type, pv.integer_value = T.PARAMETER_INTEGER, v
            elif isinstance(v, float):
                pv.type, pv.double_value = T.PARAMETER_DOUBLE, v
            else:
                pv.type, pv.string_value = T.PARAMETER_STRING, str(v)
            req.parameters.append(Parameter(name=k, value=pv))
        with self._lock:
            res = self._call(self._client(node, "set"), req, 2.0)
        if res is None:
            return {k: (False, f"{node} set_parameters 응답 없음") for k in kv}
        return {p.name: (bool(r.successful), r.reason or ("" if r.successful else "rejected"))
                for p, r in zip(req.parameters, res.results)}

    def confirmed_updates(self, node, keys, since, wait=1.0):
        name = node.strip("/").split("/")[-1]
        end = time.monotonic() + wait
        found = set()
        while time.monotonic() < end:
            for lg in list(self.logs):
                if lg["mono"] < since or lg["node"].split(".")[-1] != name:
                    continue
                for k in keys:
                    if f"param updated: {k} =" in lg["msg"]:
                        found.add(k)
            if found >= set(keys):
                break
            time.sleep(0.05)
        return found

    # ---------- 상태 ----------
    def telemetry(self):
        tel = {k: v for k, v in self.tel.items()}
        topics = ["/scan", "/odom", "/plan/gap", "/plan/lane", "/plan/active", "/drive", "/drive_raw", "/mode",
                  "/safety/status"]
        if self.cfg.get("monitor_camera"):
            topics.append(self.cfg.get("camera_topic", "/flir_camera/image_raw"))
        tel["rates"] = {tp: round(self._rate(tp), 1) for tp in topics}
        # 오래된 값은 지운다 (토픽이 끊겼는데 마지막 값이 계속 보이는 것 방지)
        for key, tp in (("mode", "/mode"), ("safety", "/safety/status"), ("odom_v", "/odom"),
                        ("cmd_speed", "/drive"), ("lane_conf", "/plan/lane"), ("gap_conf", "/plan/gap")):
            if tel["rates"].get(tp, 0.0) == 0.0:
                tel.pop(key, None)
        return tel

    def count_publishers(self, topic):
        try:
            return self.node.count_publishers(topic)
        except Exception:
            return None

    def publish_marker(self, text):
        from std_msgs.msg import String
        self._marker_pub.publish(String(data=text))

    def recent_logs(self, n):
        out = [dict(l) for l in list(self.logs)[-n:]]
        for l in out:
            l.pop("mono", None)
        return out

    # ---------- 녹화 ----------
    def start_bag(self, out_dir, topics):
        log = open(Path(out_dir).parent / "bag_record.log", "w", encoding="utf-8")
        proc = subprocess.Popen(["ros2", "bag", "record", "-o", out_dir, *topics], stdout=log,
                                stderr=subprocess.STDOUT, start_new_session=True)
        time.sleep(0.5)
        if proc.poll() is not None:
            log.close()
            raise RuntimeError("ros2 bag record 가 바로 종료됨. bag_record.log 확인")
        return {"proc": proc, "dir": out_dir, "log": log}

    def stop_bag(self, handle):
        proc = handle["proc"]
        try:
            os.killpg(proc.pid, signal.SIGINT)   # Ctrl+C 와 같음: 메타데이터를 정상 기록
            proc.wait(timeout=20)
        except Exception:
            proc.terminate()
            try:
                proc.wait(timeout=5)
            except Exception:
                proc.kill()
        handle["log"].close()
        d = Path(handle["dir"])
        size = sum(f.stat().st_size for f in d.rglob("*") if f.is_file()) if d.exists() else 0
        return {"dir": str(d), "returncode": proc.returncode, "size_mb": round(size / 1e6, 1),
                "metadata_ok": (d / "metadata.yaml").exists()}

    def close(self):
        self._stop.set()
        try:
            self._exec.shutdown()
            self.node.destroy_node()
        except Exception:
            pass
