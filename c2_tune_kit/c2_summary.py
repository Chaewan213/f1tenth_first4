#!/usr/bin/env python3
"""c2 주행 기록(transition.csv) 요약 — 튜닝 run 끼리 비교용.

사용 (Jetson):
    python3 ~/c2_tune/c2_summary.py            # 최근 5개 run
    python3 ~/c2_tune/c2_summary.py -n 10
    python3 ~/c2_tune/c2_summary.py --since 20261213_1400
결과는 화면 표 + ~/c2_tune_summary.csv (누적, 같은 run 은 한 번만).

열 설명
  drive_s     RB 를 누르고 실제로 명령이 나간 시간 (STOP 제외)
  G>L / L>G   전환 횟수
  gap_v / lane_v  모드별 평균 명령 속도 (m/s)
  gap_top%    GAP 에서 v4 최고속(fast) 근처로 달린 비율
  gap_sat%    GAP 조향이 한계(0.35 rad 이상)에 붙은 비율
  lane_sat%   LANE 조향 0.39 rad 이상 비율
  aeb         LANE 경로 AEB 로 멈춘 틱 수 (25 ms/틱)
  stops       데드맨(RB 놓음)·정지요청 말고 멈춘 이유
  GL_jump_max GAP->LANE 인계 순간 조향 변화 최대 (도). 인계 보호가 켜져 있으면 작아야 함
  fallback    조향이 안 맞아 대기 시간(기본 1 s) 뒤 강제로 넘긴 횟수
  reverse     막혀서 후진한 횟수 (giveup = 20 s 안에 3번 넘어 포기)
랩 타임·바퀴 수는 현장에서 재서 라벨이나 메모로 남긴다.
"""
import argparse
import csv
from collections import Counter
from datetime import datetime
from pathlib import Path

HOME = Path.home()
TICK = 0.025
IGNORED_STOPS = {'autonomous_deadman_inactive', 'stop_requested'}


def run_time(path):
    # c2_transition_logs_YYYYMMDD_HHMMSS_ffffff
    parts = path.parent.name.split('_')
    return datetime.strptime(parts[3] + parts[4], '%Y%m%d%H%M%S')


def tune_entries():
    log = HOME / 'c2_tune_runs.log'
    out = []
    if log.is_file():
        for line in log.read_text(encoding='utf-8').splitlines():
            try:
                stamp, rest = line.split(' | ', 1)
                out.append((datetime.strptime(stamp, '%Y%m%d_%H%M%S'), rest))
            except ValueError:
                continue
    return out


def match(t, entries):
    best = None
    for when, rest in entries:
        if 0 <= (t - when).total_seconds() <= 180:
            best = rest
    return best or '(tune_run.sh 없이 실행 — 설정 기록 없음)'


def f(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return None


def summarize(path):
    rows = list(csv.DictReader(path.open(encoding='utf-8')))
    if not rows:
        return None
    gap = [r for r in rows if r['selected'] == 'GAP']
    lane = [r for r in rows if r['selected'] == 'LANE']
    stops = Counter(r['reason'] for r in rows if r['selected'] == 'STOP'
                    and r['reason'] not in IGNORED_STOPS)
    aeb = sum(1 for r in rows if r['reason'] == 'safety_AEB')

    def mean_speed(rs):
        v = [f(r['speed']) for r in rs if f(r['speed']) is not None]
        return sum(v) / len(v) if v else 0.0

    def share(rs, pred):
        return 100.0 * sum(1 for r in rs if pred(r)) / len(rs) if rs else 0.0

    gap_speeds = [f(r['speed']) or 0.0 for r in gap]
    top = max(gap_speeds) if gap_speeds else 0.0
    last = rows[-1]
    jumps, prev = [], None
    for r in rows:
        if r['selected'] in ('GAP', 'LANE'):
            if prev is not None and prev['selected'] == 'GAP' and r['selected'] == 'LANE':
                jumps.append(abs((f(r['steering']) or 0) - (f(prev['steering']) or 0)))
            prev = r
    fallback = sum(1 for a, b in zip(rows, rows[1:])
                   if b.get('handoff') == 'fallback' and a.get('handoff') != 'fallback')
    reverses = sum(1 for a, b in zip(rows, rows[1:])
                   if b.get('recovery') == 'reverse' and a.get('recovery') != 'reverse')
    giveup = any(r.get('recovery') == 'giveup' for r in rows)
    return {
        'run': path.parent.name.replace('c2_transition_logs_', '')[:15],
        'drive_s': round((len(gap) + len(lane)) * TICK, 1),
        'G>L': last.get('gap_to_lane') or 0,
        'L>G': last.get('lane_to_gap') or 0,
        'gap_v': round(mean_speed(gap), 2),
        'lane_v': round(mean_speed(lane), 2),
        'gap_top%': round(share(gap, lambda r: (f(r['speed']) or 0) >= top - 0.03), 1) if gap else 0,
        'gap_sat%': round(share(gap, lambda r: abs(f(r['steering']) or 0) >= 0.35), 1),
        'lane_sat%': round(share(lane, lambda r: abs(f(r['steering']) or 0) >= 0.39), 1),
        'aeb': aeb,
        'stops': ' '.join(f'{k}:{v}' for k, v in stops.most_common(3)) or '-',
        'GL_jump_max': round(max(jumps) * 57.2958, 1) if jumps else '-',
        'guard': (rows[-1].get('handoff') if 'handoff' in rows[-1] else 'none'),
        'fallback': fallback,
        'reverse': f'{reverses}{" giveup" if giveup else ""}',
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('-n', type=int, default=5, help='최근 몇 개 run (기본 5)')
    ap.add_argument('--since', help='YYYYMMDD_HHMM 이후 run 전부')
    args = ap.parse_args()
    paths = sorted(HOME.glob('c2_transition_logs_*/transition.csv'), key=run_time)
    if args.since:
        since = datetime.strptime(args.since, '%Y%m%d_%H%M')
        paths = [p for p in paths if run_time(p) >= since]
    else:
        paths = paths[-args.n:]
    entries = tune_entries()
    out_csv = HOME / 'c2_tune_summary.csv'
    done = set()
    if out_csv.is_file():
        done = {r['run'] for r in csv.DictReader(out_csv.open(encoding='utf-8'))}
    new_rows = []
    for p in paths:
        s = summarize(p)
        if s is None:
            continue
        s['settings'] = match(run_time(p), entries)
        cols = ['run', 'drive_s', 'G>L', 'L>G', 'gap_v', 'lane_v', 'gap_top%', 'gap_sat%', 'lane_sat%', 'aeb', 'GL_jump_max', 'fallback', 'reverse', 'stops']
        print('  '.join(f'{c}={s[c]}' for c in cols))
        print('    설정:', s['settings'])
        if s['run'] not in done:
            new_rows.append(s)
    if new_rows and out_csv.is_file():
        with out_csv.open(encoding='utf-8') as fh:
            header = next(csv.reader(fh), [])
        if header != list(new_rows[0].keys()):          # 열 구성이 바뀐 옛 파일은 따로 보관
            out_csv.rename(out_csv.with_name(f'c2_tune_summary_old_{datetime.now():%m%d_%H%M%S}.csv'))
    if new_rows:
        write_header = not out_csv.is_file()
        with out_csv.open('a', newline='', encoding='utf-8') as fh:
            w = csv.DictWriter(fh, fieldnames=list(new_rows[0].keys()))
            if write_header:
                w.writeheader()
            w.writerows(new_rows)
        print(f'→ {out_csv} 에 {len(new_rows)}줄 추가')


if __name__ == '__main__':
    main()
