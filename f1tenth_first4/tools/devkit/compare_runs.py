#!/usr/bin/env python3
"""compare_runs.py — 여러 run 의 핵심 지표와 "바꾼 파라미터" 를 한 표로 비교한다.

  python3 compare_runs.py ~/devkit_runs/20261208_1530_a ~/devkit_runs/20261208_1545_b
  python3 compare_runs.py --last 5                 # config.json 의 runs_dir 에서 최근 5개
  python3 compare_runs.py --last 5 --out compare.md

ai_report/timeseries.csv 가 있으면 그것을, 없으면 telemetry.csv 를 쓴다 (bag 분석 결과가 더 정확).
결과 markdown 을 AI 에게 그대로 주고 "어떤 변경이 효과가 있었나" 를 물으면 된다.
"""

import argparse
import csv
import json
import os
import sys
from collections import Counter
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from run_report import changes, fnum, segments, stop_episodes  # noqa: E402


def load_rows(d):
    for f in (d / "ai_report" / "timeseries.csv", d / "telemetry.csv"):
        if f.exists():
            with open(f, encoding="utf-8") as fh:
                rows = []
                for r in csv.DictReader(fh):
                    row = {k: (fnum(v) if fnum(v) is not None else (v or None)) for k, v in r.items()}
                    if row.get("t") is not None:
                        rows.append(row)
                return rows, f.relative_to(d).as_posix()
    return [], None


def kpis(d):
    meta = json.loads((d / "meta.json").read_text(encoding="utf-8")) if (d / "meta.json").exists() else {}
    rows, src = load_rows(d)
    k = {"run": d.name, "label": meta.get("label", d.name), "notes": meta.get("notes", ""),
         "commit": (meta.get("git") or {}).get("commit", "?"),
         "dirty": len((meta.get("git") or {}).get("dirty_files", []) or []),
         "src": src, "params": meta.get("params") or {}, "mock": meta.get("devkit_mode") == "mock"}
    if not rows:
        return k
    t_end = rows[-1]["t"]
    k["dur"] = round(t_end - rows[0]["t"], 1)
    modes = [(r["t"], r.get("mode")) for r in rows]
    ch = changes(modes)
    lg = [t for (t, v), (_, p) in zip(ch[1:], ch) if p == "LANE" and v == "GAP"]
    laps = [b - a for a, b in zip(lg, lg[1:])]
    k["laps"] = ", ".join(f"{x:.2f}" for x in laps) or "—"
    k["best_lap"] = round(min(laps), 2) if laps else None
    vkey = "odom_v" if any(r.get("odom_v") is not None for r in rows) else "cmd_speed"
    vs = [r[vkey] for r in rows if isinstance(r.get(vkey), float)]
    mv = [v for v in vs if v > 0.1]
    k["v_mean"] = round(sum(mv) / len(mv), 2) if mv else None
    k["v_max"] = round(max(vs), 2) if vs else None
    segs = segments(modes, t_end)
    k["mode_changes"] = max(len(segs) - 1, 0)
    k["short_modes"] = sum(1 for a, b, m in segs[1:-1] if b - a < 1.0)
    k["safe_time"] = round(sum(b - a for a, b, m in segs if m == "SAFE"), 1)
    ss = [s for s in segments([(r["t"], r.get("safety")) for r in rows], t_end) if s[2] not in ("OK", None)]
    k["safety"] = ", ".join(f"{a}×{n}" for a, n in Counter(s[2] for s in ss).items()) or "0"
    stops, _ = stop_episodes(rows)
    k["stops"] = sum(1 for a, b in stops if a > rows[0]["t"] + 0.3 and b < t_end - 0.3)
    lim = Counter(r.get("speed_limiter") for r in rows if r.get("speed_limiter") and isinstance(r.get(vkey), float)
                  and r[vkey] > 0.1)
    tot = sum(lim.values())
    k["top_limiter"] = ", ".join(f"{a} {100 * n / tot:.0f}%" for a, n in lim.most_common(2)) if tot else "—"
    return k


def compare(dirs):
    ks = [kpis(Path(d).expanduser().resolve()) for d in dirs]
    L = ["# run 비교\n"]
    cols = [("label", "라벨"), ("dur", "길이 s"), ("laps", "자동 랩 s"), ("best_lap", "최고 랩 s"), ("v_mean", "평균 속도"),
            ("v_max", "최고 속도"), ("mode_changes", "모드 전환"), ("short_modes", "깜빡임"), ("safe_time", "SAFE s"),
            ("safety", "안전 개입"), ("stops", "중간 정지"), ("top_limiter", "주요 속도 제한"), ("commit", "commit"),
            ("src", "데이터")]
    L.append("| 항목 | " + " | ".join(k["run"] for k in ks) + " |")
    L.append("|---|" + "---|" * len(ks))
    for key, name in cols:
        L.append(f"| {name} | " + " | ".join(str(k.get(key) if k.get(key) is not None else "—").replace("|", "/")
                                           for k in ks) + " |")
    L.append("| 메모 | " + " | ".join((k.get("notes") or "—").replace("|", "/").replace("\n", " ") for k in ks) + " |")
    if any(k.get("mock") for k in ks):
        L.append("\n⚠ mock 모드 기록이 섞여 있음 (가짜 데이터)")
    if any(k.get("dirty") for k in ks):
        L.append("\n⚠ 커밋 안 된 코드로 달린 run 이 있음: "
                 + ", ".join(f"{k['run']}({k['dirty']}개)" for k in ks if k.get("dirty")))
    keys = sorted({p for k in ks for p in k["params"]})
    both = [p for p in keys if all(p in k["params"] for k in ks)]
    diff = [p for p in both if len({json.dumps(k["params"][p]) for k in ks}) > 1]
    partial = [p for p in keys if p not in both]
    L.append(f"\n## 다른 파라미터 ({len(diff)}개, 시작 시점 기준)\n")
    if partial:
        L.append(f"_일부 run 에만 기록된 파라미터 {len(partial)}개는 비교에서 뺐음 (노드 버전 차이 또는 devkit 없이 녹화한 run)._\n")
    if diff:
        L.append("| 파라미터 | " + " | ".join(k["run"] for k in ks) + " |")
        L.append("|---|" + "---|" * len(ks))
        for p in diff:
            L.append(f"| `{p}` | " + " | ".join(str(k["params"].get(p, "—")) for k in ks) + " |")
    else:
        L.append("_모두 같음 (또는 meta.json 에 파라미터 없음)_")
    L.append("\n읽는 법: 깜빡임 = 1초 미만 모드 구간 수, 주요 속도 제한은 bag 분석(ai_report)이 있을 때만 나옴. "
             "주행 중에 바꾼 파라미터는 각 run 의 summary.md '주행 중 파라미터 변경' 참고.")
    return "\n".join(L) + "\n"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("runs", nargs="*")
    ap.add_argument("--last", type=int, help="runs_dir 의 최근 N개")
    ap.add_argument("--runs-dir")
    ap.add_argument("--out")
    a = ap.parse_args()
    dirs = list(a.runs)
    if a.last:
        rd = a.runs_dir or json.loads((HERE / "config.json").read_text(encoding="utf-8")).get("runs_dir", "~/devkit_runs")
        rd = Path(os.path.expanduser(rd))
        dirs += [str(d) for d in sorted(rd.iterdir(), reverse=True) if (d / "meta.json").exists()][: a.last][::-1]
    if len(dirs) < 2:
        ap.error("비교할 run 이 2개 이상 필요합니다")
    md = compare(dirs)
    if a.out:
        Path(a.out).write_text(md, encoding="utf-8")
        print(a.out)
    else:
        print(md)


if __name__ == "__main__":
    main()
