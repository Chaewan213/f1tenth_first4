#!/usr/bin/env python3
"""튜닝용 YAML 만들기 — 원본은 그대로 두고 값만 바꾼 새 파일을 만든다.

팀 설정(차선·tracker·safety_filter 등, run_c2 --camera-params 로 넘김):
    python3 ~/c2_tune/yset.py team <원본.yaml> <새.yaml> tracker.lane.lookahead_l0=0.8 tracker.a_lat_max=4.0
    → 노드 이름 다음의 ros__parameters 는 자동으로 붙는다 (tracker.lane.lookahead_l0 = tracker/ros__parameters/lane/lookahead_l0)

v4 설정(tune_run.sh 두 번째 인자로 넘김):
    python3 ~/c2_tune/yset.py v4 <원본.yaml|none> <새.yaml> brake_start_dist=1.3
    → 원본 v4 yaml 의 값을 이어받고 지정한 값만 바꾼다 (none 이면 v4 기본값에서 시작)

검사
  - 없는 키는 거부 (오타로 값이 조용히 무시되는 것 방지). v4 키는 ~/fast_disparity_node_v4.py 의 기본값 목록으로 확인
  - 원래 값이 실수면 실수로 저장 (ROS 2 는 1 과 1.0 을 다른 타입으로 보고 노드 시작을 거부함)
  - 바뀐 값을 화면에 출력
"""
import ast
import re
import sys
from pathlib import Path

import yaml


def number(text):
    try:
        return ast.literal_eval(text)
    except (ValueError, SyntaxError):
        return text


def as_type(old, new, key):
    if isinstance(old, bool) or isinstance(new, bool):
        if not isinstance(new, bool):
            sys.exit(f'STOP: {key} 는 true/false 값이어야 함 (입력 {new!r})')
        return new
    if isinstance(old, float):
        if not isinstance(new, (int, float)):
            sys.exit(f'STOP: {key} 는 숫자여야 함 (입력 {new!r})')
        return float(new)
    if isinstance(old, int) and not isinstance(new, int):
        sys.exit(f'STOP: {key} 는 정수여야 함 (입력 {new!r})')
    return new


def pairs(items):
    out = []
    for item in items:
        if '=' not in item:
            sys.exit(f'STOP: 키=값 형식이 아님: {item}')
        key, value = item.split('=', 1)
        out.append((key.strip(), number(value.strip())))
    if not out:
        sys.exit('STOP: 바꿀 값이 없음')
    return out


def team(src, dst, items):
    data = yaml.safe_load(Path(src).expanduser().read_text())
    for key, value in pairs(items):
        node, *path = key.split('.')
        if not path:
            sys.exit(f'STOP: <노드>.<키> 형식이어야 함: {key}')
        cur = data.get(node, {}).get('ros__parameters')
        if not isinstance(cur, dict):
            sys.exit(f'STOP: 노드 블록 없음: {node}')
        for part in path[:-1]:
            cur = cur.get(part)
            if not isinstance(cur, dict):
                sys.exit(f'STOP: 키 없음: {key}')
        if path[-1] not in cur:
            sys.exit(f'STOP: 키 없음: {key} (오타 확인)')
        old = cur[path[-1]]
        cur[path[-1]] = as_type(old, value, key)
        print(f'  {key}: {old} -> {cur[path[-1]]}')
    write(dst, data, f'# yset.py team: {src} 에서 {" ".join(items)}\n')


def v4_defaults():
    text = (Path.home() / 'fast_disparity_node_v4.py').read_text()
    block = text[text.index('params = {'):]
    block = block[:block.index('}') + 1]
    return {k: number(v) for k, v in re.findall(r'"(\w+)":\s*([-0-9.eE]+)', block)}


def v4(src, dst, items):
    defaults = v4_defaults()
    params = {}
    if src != 'none':
        loaded = yaml.safe_load(Path(src).expanduser().read_text()) or {}
        params = dict(loaded.get('/**', {}).get('ros__parameters', {}))
    for key, value in pairs(items):
        if key not in defaults:
            sys.exit(f'STOP: v4 에 없는 파라미터: {key}')
        old = params.get(key, defaults[key])
        params[key] = as_type(defaults[key], value, key)
        print(f'  {key}: {old} -> {params[key]}  (v4 기본 {defaults[key]})')
    for key, value in params.items():
        params[key] = as_type(defaults.get(key, value), value, key)
    write(dst, {'/**': {'ros__parameters': params}},
          f'# yset.py v4: {src} 에서 {" ".join(items)}\n')


def write(dst, data, header):
    out = Path(dst).expanduser()
    if out.exists():
        sys.exit(f'STOP: 이미 있는 파일: {out} (다른 이름으로)')
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(header + yaml.safe_dump(data, sort_keys=False, allow_unicode=True))
    print(f'→ {out}')


def main():
    if len(sys.argv) < 5 or sys.argv[1] not in ('team', 'v4'):
        sys.exit(__doc__)
    kind, src, dst, items = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4:]
    (team if kind == 'team' else v4)(src, dst, items)


if __name__ == '__main__':
    main()
