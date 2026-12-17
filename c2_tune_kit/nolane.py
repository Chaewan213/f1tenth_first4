#!/usr/bin/env python3
"""GAP(라이다) 주행 구간마다 '왜 차선으로 안 넘어갔는지' 보여 준다.

사용: python3 ~/c2_tune/nolane.py            (가장 최근 주행)
      python3 ~/c2_tune/nolane.py <transition.csv>
열: 시작시각  길이  차선신뢰도>=0.55 비율  GAP점수=0 비율  둘다 비율  차선신뢰도 최대  막은 조건
  막은 조건  '차선'  = 카메라 신뢰도가 0.55 를 못 넘음
             'GAP'   = 양옆 0.7 m 안에 벽/반사(점수 0.5·1.0) → 통로 안으로 판단
             '조향'  = 둘 다 맞았지만 인계 보호가 v4/카메라 조향 차이로 기다림
             '확인'  = 조건은 맞았지만 5번 연속 확인 전에 끊김
"""
import csv, glob, os, sys
num = lambda x: float(x) if x not in (None, '', 'None') else None
paths = sorted(glob.glob(os.path.expanduser('~/c2_transition_logs_*/transition.csv')))
f = sys.argv[1] if len(sys.argv) > 1 else paths[-1]
rows = list(csv.DictReader(open(f)))
print('파일', f)
segs, cur = [], []
for r in rows:
    if r['selected'] == 'GAP':
        cur.append(r)
    else:
        if cur: segs.append((cur, r['selected'])); cur = []
if cur: segs.append((cur, 'END'))
print(f"{'시작':>12} {'길이s':>6} {'차선OK%':>7} {'GAP0%':>6} {'둘다%':>6} {'차선최대':>7}  다음   막은 조건")
for seg, nxt in segs:
    if len(seg) < 20:           # 0.5 s 미만은 생략
        continue
    lc = [num(r['lane_confidence']) or 0 for r in seg]
    gc = [num(r['gap_confidence']) for r in seg]
    lane_ok = [v >= 0.55 for v in lc]; gap0 = [g == 0.0 for g in gc]
    both = [a and b for a, b in zip(lane_ok, gap0)]
    wait = sum(1 for r in seg if r.get('handoff') in ('wait',))
    p = lambda xs: round(100 * sum(xs) / len(xs))
    if nxt == 'LANE':
        why = '(넘어감)'
    elif sum(both) == 0:
        why = '차선' if sum(gap0) > sum(lane_ok) else 'GAP'
        if sum(lane_ok) == 0 and sum(gap0) == 0: why = '차선+GAP'
    elif wait:
        why = '조향'
    else:
        why = '확인'
    print(f"{seg[0]['time'][11:23]:>12} {len(seg)*0.025:6.1f} {p(lane_ok):7d} {p(gap0):6d} {p(both):6d} {max(lc):7.2f}  {nxt:5s}  {why}")
