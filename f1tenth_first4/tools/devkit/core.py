"""devkit 핵심 로직 (ROS 없이 동작). ROS 연결은 adapter 가 맡는다.

adapter 가 제공해야 하는 것 (ros_adapter.RosAdapter, mock_adapter.MockAdapter):
  mode                         "ros2" | "mock"
  list_nodes() -> [str]
  get_params(node, keys) -> (connected: bool, {key: value}, missing: [key])
  set_params(node, {key: value}) -> {key: (ok: bool, reason: str)}
  confirmed_updates(node, keys, since_mono) -> set(key)   # /rosout 의 "param updated" 확인
  telemetry() -> dict                                     # 아래 Hub.telemetry 참고
  count_publishers(topic) -> int | None
  publish_marker(text) -> None
  recent_logs(n) -> [dict]
  start_bag(out_dir, topics) -> handle | None ; stop_bag(handle) -> dict
  close()
"""

import csv
import json
import os
import re
import shutil
import subprocess
import threading
import time
from pathlib import Path

from schema import FIELD_BY_ID, FIELDS, nodes_in_schema, validate_changes

SAFE_NAME_RE = re.compile(r"^[A-Za-z0-9가-힣_\- ]{1,40}$")


def now_str():
    return time.strftime("%Y-%m-%d %H:%M:%S")


def ros_yaml(values_by_node):
    """{node: {key: value}} → ROS 2 params YAML. 점이 있는 키(lane.v_max)는 중첩으로 쓴다."""
    lines = []
    for node, vals in values_by_node.items():
        if not vals:
            continue
        lines.append(f"{node.lstrip('/')}:")
        lines.append("  ros__parameters:")
        tree = {}
        for key, val in vals.items():
            parts = key.split(".")
            cur = tree
            for p in parts[:-1]:
                cur = cur.setdefault(p, {})
            cur[parts[-1]] = val

        def emit(d, indent):
            for k, v in d.items():
                if isinstance(v, dict):
                    lines.append(" " * indent + f"{k}:")
                    emit(v, indent + 2)
                else:
                    lines.append(" " * indent + f"{k}: {yaml_scalar(v)}")

        emit(tree, 4)
        lines.append("")
    return "\n".join(lines)


def yaml_scalar(v):
    if isinstance(v, bool):
        return "true" if v else "false"
    if isinstance(v, int):
        return str(v)
    if isinstance(v, float):
        s = repr(round(v, 6))
        return s if ("." in s or "e" in s) else s + ".0"   # ROS 2 는 실수에 소수점이 필요
    return str(v)


class JsonStore:
    def __init__(self, path, default):
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.default = default

    def load(self):
        try:
            return json.loads(self.path.read_text(encoding="utf-8"))
        except Exception:
            return json.loads(json.dumps(self.default))

    def save(self, data):
        tmp = self.path.with_suffix(".tmp")
        tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
        os.replace(tmp, self.path)


class PresetStore:
    """프리셋: {id: 값} 을 profiles/<이름>.json 으로 저장."""

    def __init__(self, d):
        self.dir = Path(d)
        self.dir.mkdir(parents=True, exist_ok=True)

    def _path(self, name):
        name = (name or "").strip()
        if not SAFE_NAME_RE.match(name):
            raise ValueError("프리셋 이름은 한글/영문/숫자/_/-/공백 1~40자만 가능합니다.")
        return self.dir / f"{name}.json"

    def list(self):
        out = []
        for p in sorted(self.dir.glob("*.json")):
            try:
                d = json.loads(p.read_text(encoding="utf-8"))
                out.append({"name": p.stem, "updated_at": d.get("updated_at"), "note": d.get("note", ""),
                            "count": len(d.get("values", {}))})
            except Exception:
                continue
        return out

    def save(self, name, values, note=""):
        payload = {"name": name.strip(), "updated_at": now_str(), "note": note, "values": values}
        self._path(name).write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
        return payload

    def load(self, name):
        p = self._path(name)
        if not p.exists():
            raise FileNotFoundError(f"프리셋이 없습니다: {name}")
        return json.loads(p.read_text(encoding="utf-8"))

    def delete(self, name):
        p = self._path(name)
        if p.exists():
            p.unlink()


class LapTimer:
    """LANE → GAP 전환을 한 바퀴 경계로 본다 (코스: 차선 1/4 → 통로 3/4, 한 방향)."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.last_mode = None
        self.boundaries = []      # LANE→GAP 전환 시각 (time.time)
        self.manual = []          # 수동 랩 버튼 시각
        self.transitions = []     # (t, from, to)

    def on_mode(self, mode, t):
        if mode and mode != self.last_mode:
            if self.last_mode is not None:
                self.transitions.append((t, self.last_mode, mode))
                if self.last_mode == "LANE" and mode == "GAP":
                    self.boundaries.append(t)
            self.last_mode = mode

    def manual_lap(self, t):
        self.manual.append(t)

    def summary(self):
        def laps(ts):
            return [round(b - a, 2) for a, b in zip(ts, ts[1:])]
        return {
            "auto_count": len(self.boundaries),
            "auto_laps": laps(self.boundaries),
            "manual_laps": laps(self.manual),
            "transitions": [{"t": round(t, 2), "from": a, "to": b} for t, a, b in self.transitions[-20:]],
        }


class Recorder:
    """주행 기록: run 폴더 = meta.json + events.jsonl + telemetry.csv (+ bag/ 은 adapter 가 녹화)."""

    TELEMETRY_COLS = ["t", "mode", "safety", "odom_v", "cmd_speed", "cmd_steer", "raw_speed", "raw_steer",
                      "lane_conf", "lane_n", "gap_conf", "gap_n", "active_src", "target_x", "target_y",
                      "scan_front", "scan_left", "scan_right", "battery_v"]

    def __init__(self, runs_dir):
        self.runs_dir = Path(os.path.expanduser(runs_dir))
        self.runs_dir.mkdir(parents=True, exist_ok=True)
        self.active = None       # dict: dir, t0, label, bag, csv_f, writer, events_f
        self.lock = threading.Lock()

    def start(self, label, notes, preset_key, topics, meta_extra, adapter):
        with self.lock:
            if self.active:
                raise ValueError("이미 기록 중입니다.")
            label = re.sub(r"[^A-Za-z0-9가-힣_\-]", "_", (label or "run").strip())[:40] or "run"
            d = self.runs_dir / f"{time.strftime('%Y%m%d_%H%M%S')}_{label}"
            d.mkdir(parents=True)
            meta = {"label": label, "notes": notes, "preset": preset_key, "topics": topics,
                    "start_time": now_str(), "start_unix": time.time()}
            meta.update(meta_extra)
            (d / "meta.json").write_text(json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8")
            bag = adapter.start_bag(str(d / "bag"), topics) if topics else None
            csv_f = open(d / "telemetry.csv", "w", newline="", encoding="utf-8")
            w = csv.writer(csv_f)
            w.writerow(self.TELEMETRY_COLS)
            self.active = {"dir": d, "t0": time.time(), "label": label, "bag": bag, "csv_f": csv_f,
                           "writer": w, "events_f": open(d / "events.jsonl", "a", encoding="utf-8")}
        self.event("record_start", {"label": label, "notes": notes, "preset": preset_key})
        return str(d)

    def event(self, kind, detail):
        with self.lock:
            if not self.active:
                return
            rec = {"t": round(time.time(), 3), "rel": round(time.time() - self.active["t0"], 3),
                   "type": kind, "detail": detail}
            self.active["events_f"].write(json.dumps(rec, ensure_ascii=False) + "\n")
            self.active["events_f"].flush()

    def telemetry_row(self, tel):
        with self.lock:
            if not self.active:
                return
            row = [round(time.time() - self.active["t0"], 3)]
            for c in self.TELEMETRY_COLS[1:]:
                v = tel.get(c)
                row.append("" if v is None else (round(v, 4) if isinstance(v, float) else v))
            self.active["writer"].writerow(row)

    def stop(self, adapter, final_meta):
        with self.lock:
            if not self.active:
                raise ValueError("기록 중이 아닙니다.")
            a = self.active
            self.active = None
        bag_info = adapter.stop_bag(a["bag"]) if a["bag"] is not None else {}
        a["csv_f"].close()
        rec = {"t": round(time.time(), 3), "rel": round(time.time() - a["t0"], 3), "type": "record_stop",
               "detail": bag_info}
        a["events_f"].write(json.dumps(rec, ensure_ascii=False) + "\n")
        a["events_f"].close()
        mp = a["dir"] / "meta.json"
        meta = json.loads(mp.read_text(encoding="utf-8"))
        meta.update(final_meta)
        meta.update({"end_time": now_str(), "duration_s": round(time.time() - a["t0"], 2), "bag": bag_info})
        mp.write_text(json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8")
        return str(a["dir"])

    def status(self):
        with self.lock:
            if not self.active:
                return {"recording": False}
            return {"recording": True, "dir": str(self.active["dir"]), "label": self.active["label"],
                    "elapsed": round(time.time() - self.active["t0"], 1),
                    "bag": self.active["bag"] is not None}

    def list_runs(self):
        out = []
        for d in sorted(self.runs_dir.iterdir(), reverse=True):
            if not d.is_dir() or not (d / "meta.json").exists():
                continue
            try:
                m = json.loads((d / "meta.json").read_text(encoding="utf-8"))
            except Exception:
                m = {}
            size = sum(f.stat().st_size for f in d.rglob("*") if f.is_file())
            out.append({"id": d.name, "label": m.get("label"), "start": m.get("start_time"),
                        "duration_s": m.get("duration_s"), "notes": m.get("notes", ""),
                        "laps": (m.get("laps") or {}).get("auto_laps"),
                        "size_mb": round(size / 1e6, 1),
                        "has_bag": (d / "bag" / "metadata.yaml").exists(),
                        "reports": sorted(p.name for p in d.glob("ai_report*.zip"))})
        return out[:100]

    def run_dir(self, run_id):
        if not re.match(r"^[A-Za-z0-9가-힣_\-]+$", run_id or ""):
            raise ValueError("잘못된 run id")
        d = self.runs_dir / run_id
        if not d.is_dir():
            raise FileNotFoundError(run_id)
        return d


def git_info(repo_dir):
    repo = Path(os.path.expanduser(repo_dir))
    info = {"repo_dir": str(repo)}
    if not (repo / ".git").exists():
        info["error"] = "git 레포를 찾지 못함 (config.json 의 repo_dir 확인)"
        return info

    def run(*args):
        try:
            return subprocess.run(["git", "-C", str(repo), *args], capture_output=True, text=True,
                                  timeout=5).stdout.strip()
        except Exception:
            return ""
    info["commit"] = run("rev-parse", "--short", "HEAD")
    info["branch"] = run("rev-parse", "--abbrev-ref", "HEAD")
    status = run("status", "--porcelain")
    info["dirty_files"] = [l[3:] for l in status.splitlines()][:50]
    return info


class Hub:
    """웹 서버가 부르는 모든 기능의 중심. adapter 하나를 감싼다."""

    def __init__(self, adapter, config, root_dir):
        self.ad = adapter
        self.cfg = config
        self.root = Path(root_dir)
        self.presets = PresetStore(self.root / "profiles")
        self.pending = JsonStore(self.root / "profiles" / "_pending.json", {})   # 재시작 필요 값
        self.history = []        # 파라미터 변경 이력 (최근 200개)
        self.laps = LapTimer()
        self.rec = Recorder(config.get("runs_dir", "~/devkit_runs"))
        self.nodes = list(config.get("nodes") or nodes_in_schema())
        self._last_safety = None
        self._stop = threading.Event()
        self._tel = {}
        self._checks_cache = None
        self._loop = threading.Thread(target=self._poll_loop, daemon=True)
        self._loop.start()

    # ---------- 파라미터 ----------
    def read_values(self):
        values, missing, conn = {}, [], {}
        for node in self.nodes:
            keys = [f["key"] for f in FIELDS if f["node"] == node]
            if not keys:
                continue
            ok, vals, miss = self.ad.get_params(node, keys)
            conn[node] = ok
            for k, v in vals.items():
                values[f"{node}:{k}"] = v
            missing += [f"{node}:{k}" for k in miss] if ok else [f"{node}:{k}" for k in keys]
        return values, missing, conn

    def state(self):
        values, missing, conn = self.read_values()
        return {
            "mode": self.ad.mode, "site_title": self.cfg.get("site_title", "F1TENTH devkit"),
            "fields": FIELDS, "values": values, "missing": missing, "node_connected": conn,
            "pending": self.pending.load(), "presets": self.presets.list(),
            "history": self.history[-50:], "available_nodes": self.ad.list_nodes(),
        }

    def apply(self, changes, source="web"):
        current, missing, conn = self.read_values()
        cur_all = dict(current)
        cur_all.update(self.pending.load())
        cleaned, _ = validate_changes(cur_all, changes)
        live, later = {}, {}
        for fid, v in cleaned.items():
            spec = FIELD_BY_ID[fid]
            (live if spec["live"] else later)[fid] = v
        results = {}
        if later:
            p = self.pending.load()
            p.update(later)
            self.pending.save(p)
            for fid in later:
                results[fid] = {"ok": True, "applied": False, "note": "재시작 필요 → YAML 에 저장"}
        by_node = {}
        for fid, v in live.items():
            if fid in missing:
                results[fid] = {"ok": False, "note": "노드에 이 파라미터가 없음 (노드 버전 확인)"}
                continue
            spec = FIELD_BY_ID[fid]
            by_node.setdefault(spec["node"], {})[spec["key"]] = v
        for node, kv in by_node.items():
            t0 = time.monotonic()
            res = self.ad.set_params(node, kv)
            confirmed = self.ad.confirmed_updates(node, list(kv), t0)
            for key, (ok, reason) in res.items():
                fid = f"{node}:{key}"
                results[fid] = {"ok": ok, "applied": ok, "confirmed": key in confirmed,
                                "note": reason or ("반영 로그 확인" if key in confirmed else "반영 로그 없음")}
        for fid, r in results.items():
            entry = {"time": now_str(), "id": fid, "old": cur_all.get(fid), "new": cleaned.get(fid),
                     "ok": r["ok"], "note": r.get("note", ""), "source": source}
            self.history.append(entry)
            self.rec.event("param_change", entry)
        self.history = self.history[-200:]
        failed = [f"{fid}: {r['note']}" for fid, r in results.items() if not r["ok"]]
        return {"ok": not failed, "results": results, "error": " / ".join(failed) if failed else None}

    def clear_pending(self, ids=None):
        p = self.pending.load()
        for fid in (ids or list(p)):
            p.pop(fid, None)
        self.pending.save(p)

    def values_by_node(self, include_pending=True):
        values, _, _ = self.read_values()
        if include_pending:
            values.update(self.pending.load())
        out = {}
        for fid, v in values.items():
            spec = FIELD_BY_ID.get(fid)
            if spec:
                out.setdefault(spec["node"], {})[spec["key"]] = v
        return out

    def yaml(self):
        vb = self.values_by_node()
        head = [f"# devkit 생성 {now_str()} — 노드 현재값 + 재시작 대기 값. 허용 목록(schema.py)에 있는 파라미터만 들어 있음",
                "# 레포의 race_params.yaml 에서 같은 키만 골라 바꾸세요 (토픽 이름 등 나머지 키는 그대로 둠)"]
        fm = vb.get("/mode_manager", {}).get("force_mode")
        if fm not in (None, "AUTO"):
            head.append(f"# [주의] force_mode = {fm}. 대회용 YAML 에는 AUTO 로 커밋하세요")
        return "\n".join(head) + "\n" + ros_yaml(vb)

    def save_preset(self, name, note=""):
        values, _, _ = self.read_values()
        values.update(self.pending.load())
        return self.presets.save(name, values, note)

    def load_preset(self, name):
        item = self.presets.load(name)
        vals = {k: v for k, v in item.get("values", {}).items() if k in FIELD_BY_ID}
        current, missing, _ = self.read_values()
        vals = {k: v for k, v in vals.items() if k not in missing or not FIELD_BY_ID[k]["live"]}
        changed = {k: v for k, v in vals.items() if current.get(k) != v}
        if not changed:
            return {"ok": True, "results": {}, "note": "바뀐 값 없음"}
        return self.apply(changed, source=f"preset:{name}")

    # ---------- 상태·점검 ----------
    def _poll_loop(self):
        while not self._stop.is_set():
            try:
                tel = self.ad.telemetry()
                t = time.time()
                mode = tel.get("mode")
                before = len(self.laps.transitions)
                self.laps.on_mode(mode, t)
                if len(self.laps.transitions) > before:
                    tr = self.laps.transitions[-1]
                    self.rec.event("mode_change", {"from": tr[1], "to": tr[2],
                                                   "lane_conf": tel.get("lane_conf"), "gap_conf": tel.get("gap_conf")})
                    if tr[1] == "LANE" and tr[2] == "GAP":
                        self.rec.event("lap_boundary", {"count": len(self.laps.boundaries)})
                s = tel.get("safety")
                if s != self._last_safety:
                    if self._last_safety is not None:
                        self.rec.event("safety_change", {"from": self._last_safety, "to": s})
                    self._last_safety = s
                self.rec.telemetry_row(tel)
                self._tel = tel
            except Exception as e:  # 텔레메트리 실패가 서버를 죽이지 않게
                self._tel = {"error": str(e)}
            self._stop.wait(0.1)

    def checks(self):
        now = time.monotonic()
        if self._checks_cache and now - self._checks_cache[0] < 1.0:
            return self._checks_cache[1]
        items = self._checks()
        self._checks_cache = (now, items)
        return items

    def _checks(self):
        tel = self._tel or {}
        rates = tel.get("rates", {})
        items = []

        def add(name, ok, detail, level="error"):
            items.append({"name": name, "ok": bool(ok), "detail": detail, "level": "ok" if ok else level})

        for topic, lo, label in (("/scan", 5.0, "라이다 /scan"), ("/odom", 10.0, "VESC /odom"),
                                 ("/plan/gap", 5.0, "갭 플래너 /plan/gap"), ("/plan/lane", 3.0, "차선 플래너 /plan/lane"),
                                 ("/drive", 10.0, "최종 명령 /drive")):
            hz = rates.get(topic, 0.0)
            add(label, hz >= lo, f"{hz:.1f} Hz (기준 {lo} Hz 이상)",
                "warn" if topic in ("/plan/lane", "/drive") else "error")
        n = self.ad.count_publishers("/drive")
        if n is not None:
            add("/drive 발행 노드 수", n == 1, f"{n}개 (safety_filter 하나만 있어야 함, 2개 이상이면 명령이 섞임)")
        s = tel.get("safety")
        add("safety 상태", s == "OK", f"{s or '수신 없음'}")
        running = set(self.ad.list_nodes())
        miss = [n for n in self.nodes if n not in running]
        add("우리 노드 실행", not miss, "모두 실행 중" if not miss else "없음: " + ", ".join(miss))
        b = tel.get("battery_v")
        cells = int(self.cfg.get("battery_cells", 3))
        if b:
            add("배터리", b / cells >= 3.7, f"{b:.2f} V ({b / cells:.2f} V/cell, 3.7 이상 권장)", "warn")
        try:
            free = shutil.disk_usage(self.rec.runs_dir).free / 1e9
            add("기록 디스크 여유", free >= 2.0, f"{free:.1f} GB", "warn")
        except Exception:
            pass
        fm = None
        if "/mode_manager" in running:      # 전체 파라미터를 매번 읽지 않고 force_mode 하나만
            ok, vals, _ = self.ad.get_params("/mode_manager", ["force_mode"])
            fm = vals.get("force_mode") if ok else None
        if fm is not None:
            add("모드 고정", fm == "AUTO", f"force_mode = {fm} (대회는 AUTO)", "warn")
        if self.pending.load():
            add("재시작 대기 값", False, f"{len(self.pending.load())}개가 YAML 에만 있음 (노드 재시작 필요)", "warn")
        return items

    def telemetry(self):
        tel = dict(self._tel or {})
        tel["laps"] = self.laps.summary()
        tel["record"] = self.rec.status()
        tel["logs"] = self.ad.recent_logs(80)
        return tel

    # ---------- 기록 ----------
    def record_start(self, label, notes, preset_key):
        presets = self.cfg.get("record_presets", {})
        if preset_key not in presets and preset_key != "none":
            raise ValueError(f"녹화 프리셋이 없습니다: {preset_key}")
        topics = presets[preset_key]["topics"] if preset_key != "none" else []
        values, missing, _ = self.read_values()
        meta = {"git": git_info(self.cfg.get("repo_dir", ".")), "params": values,
                "pending_params": self.pending.load(), "params_missing": missing,
                "params_yaml": self.yaml(), "devkit_mode": self.ad.mode}
        self.laps.reset()
        return self.rec.start(label, notes, preset_key, topics, meta, self.ad)

    def record_stop(self):
        final = {"laps": self.laps.summary(), "history_during_run": None}
        return self.rec.stop(self.ad, final)

    def marker(self, text, tag="note"):
        text = (text or "").strip()[:200] or tag
        payload = json.dumps({"tag": tag, "text": text, "t": time.time()}, ensure_ascii=False)
        self.ad.publish_marker(payload)
        self.rec.event("marker", {"tag": tag, "text": text})
        if tag == "lap":
            self.laps.manual_lap(time.time())
        return True

    def make_report(self, run_id):
        d = self.rec.run_dir(run_id)
        script = self.root / "run_report.py"
        out = subprocess.run(["python3", str(script), str(d), "--zip"], capture_output=True, text=True,
                             timeout=600)
        if out.returncode != 0:
            raise RuntimeError((out.stderr or out.stdout)[-2000:])
        return out.stdout.strip().splitlines()[-1] if out.stdout.strip() else ""

    def compare(self, ids):
        if not isinstance(ids, list) or len(ids) < 2:
            raise ValueError("비교할 run 을 2개 이상 고르세요.")
        from compare_runs import compare
        return compare([str(self.rec.run_dir(i)) for i in ids])

    def close(self):
        self._stop.set()
        if self.rec.active:
            try:
                self.record_stop()
            except Exception:
                pass
        self.ad.close()
