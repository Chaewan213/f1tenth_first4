#!/usr/bin/env bash
# 원본 c2 폴더(기본 ~/c2_gap_direct_1ms, 인자로 바꿈)를 복사해 ~/c2_tune 을 만든다. 원본은 건드리지 않는다.
# 바뀌는 것 (c2.launch.py 두 곳만):
#   - 차선 속도 상한: 환경변수 C2_LANE_SPEED (없으면 1.0 = 완주판과 같음, 0.5~2.0)
#   - v4 파라미터 파일: 환경변수 C2_V4_PARAMS (없으면 v4 기본값 = 완주판과 같음)
# 그리고 tune_run.sh, c2_summary.py, v4/*.yaml 을 넣는다.
set -eo pipefail
SRC="${1:-$HOME/c2_gap_direct_1ms}"   # 원본 폴더 (기본: 완주판). 예: bash make_c2_tune.sh ~/c2_repeat_auto_1ms
EXTRAS="${2:-}"                       # --with-guard 를 주면 인계 보호·후진 코드 포함 (기본: 원본 router 그대로)
SRC="$(realpath "$SRC")"
DST="$HOME/c2_tune"
KIT="$(dirname "$(realpath "$0")")"
[[ -d "$SRC" ]] || { echo "STOP: $SRC 없음"; exit 1; }
OLD=""
if [[ -e "$DST" ]]; then OLD="${DST}_old_$(date +%m%d_%H%M%S)"; mv "$DST" "$OLD"; fi
cp -r "$SRC" "$DST"
find "$DST" -name __pycache__ -prune -exec rm -rf {} +
python3 - "$DST/c2.launch.py" <<'PY'
import sys, pathlib
p = pathlib.Path(sys.argv[1]); s = p.read_text()
a = "LANE_SPEED = 1.0\n"
b = ("LANE_SPEED = float(os.environ.get('C2_LANE_SPEED', '1.0'))\n"
     "if not 0.5 <= LANE_SPEED <= 2.0:\n"
     "    raise ValueError(f'C2_LANE_SPEED must be 0.5-2.0 m/s, got {LANE_SPEED}')\n"
     "V4_PARAMS = os.environ.get('C2_V4_PARAMS', '')\n"
     "if V4_PARAMS and not Path(V4_PARAMS).is_file():\n"
     "    raise ValueError(f'C2_V4_PARAMS file missing: {V4_PARAMS}')\n"
     "print(f'[c2_tune] LANE_SPEED={LANE_SPEED} V4_PARAMS={V4_PARAMS or \"(v4 defaults)\"}', flush=True)\n")
c = ("            cmd=['python3', str(home / profile['LIDAR_SCRIPT']), '--ros-args',\n"
     "                 '-r', '/drive:=/c2_transition/lidar_cmd'], output='screen'))\n")
d = ("            cmd=['python3', str(home / profile['LIDAR_SCRIPT']), '--ros-args',\n"
     "                 '-r', '/drive:=/c2_transition/lidar_cmd',\n"
     "                 *(['--params-file', V4_PARAMS] if V4_PARAMS else [])], output='screen'))\n")
e = "    if driving:\n        router_args += ['-p', 'driving:=true'"
f = ("    if os.environ.get('C2_LANE_HIGH'):\n"
     "        lane_high = float(os.environ['C2_LANE_HIGH'])\n"
     "        if not 0.31 <= lane_high <= 0.95:\n"
     "            raise ValueError(f'C2_LANE_HIGH must be 0.31-0.95, got {lane_high}')\n"
     "        router_args += ['-p', f'lane_high:={lane_high}']\n" + e)
for old, new in ((a, b), (c, d), (e, f)):
    if s.count(old) != 1:
        sys.exit('STOP: c2.launch.py 가 완주판과 다름 (수정 위치를 못 찾음)')
    s = s.replace(old, new)
p.write_text(s)
print('c2.launch.py patched')
# 원래 테스트는 완주판 기본값(1.0 m/s, v4 기본값)을 확인한다 → 테스트 안에서만 환경변수를 지워
# 튜닝 값을 줘도 preflight(pytest)가 막히지 않게 한다. 테스트 내용은 그대로.
t = p.with_name('test_relay.py'); s = t.read_text()
old = "    module = load('c2.launch.py')\n    monkeypatch.setattr(Path, 'home', lambda: tmp_path)\n"
new = ("    monkeypatch.delenv('C2_LANE_SPEED', raising=False)\n"
       "    monkeypatch.delenv('C2_V4_PARAMS', raising=False)\n"
       "    monkeypatch.delenv('C2_LANE_HIGH', raising=False)\n" + old)
if s.count(old) != 1:
    sys.exit('STOP: test_relay.py 가 완주판과 다름 (수정 위치를 못 찾음)')
t.write_text(s.replace(old, new))
print('test_relay.py patched')
PY
# GAP->LANE 인계 보호: 원본이 repeat_auto(12/12 23:53 판) 일 때만 적용
RA_SHA=776aa627e094d25ec5c3e6262fd2d86913c295fba1c8bdbe9e98f2a09a32debb
if [[ "$EXTRAS" != --with-guard ]]; then
  echo "router: 원본 그대로 (인계 보호·막힘 후진 없음)"
elif [[ "$(sha256sum "$DST/command_router.py" | cut -d' ' -f1)" == "$RA_SHA" ]]; then
  cp "$KIT/repeat_auto/command_router.py" "$KIT/repeat_auto/handoff.py" "$KIT/repeat_auto/test_handoff.py" \
     "$KIT/repeat_auto/recovery.py" "$KIT/repeat_auto/test_recovery.py" "$DST/"
  echo "인계 보호 적용(끄기: C2_HANDOFF_GUARD=0), 막힘 후진은 기본 꺼짐(켜기: C2_REVERSE=1)"
else
  echo "인계 보호·후진 미적용: 원본 router 가 repeat_auto 판이 아님"
fi
cp "$KIT/tune_run.sh" "$KIT/c2_summary.py" "$KIT/yset.py" "$KIT/nolane.py" "$KIT/step.sh" "$KIT/TUNING_RUNBOOK.md" "$DST/"
mkdir -p "$DST/v4" && cp "$KIT"/v4/*.yaml "$DST/v4/"
python3 -m py_compile "$DST/c2.launch.py" "$DST/c2_summary.py" "$DST/yset.py" "$DST/nolane.py"
PY="$HOME/venvs/lane_onnx/bin/python"; [[ -x "$PY" ]] || PY=python3   # preflight 와 같은 파이썬
(cd "$DST" && C2_LANE_SPEED=1.2 C2_LANE_HIGH=0.5 C2_V4_PARAMS="$DST/v4/g1_fast9000.yaml" "$PY" -m pytest -q -p no:cacheprovider . ) || { echo "STOP: 테스트 실패"; exit 1; }
find "$DST" -name __pycache__ -prune -exec rm -rf {} +
echo "$(basename "$SRC")" > "$DST/SOURCE"
# 같은 원본으로 다시 설치하면 튜닝 진행 상태(채택 기록, 만든 후보 yaml)를 이어받는다
if [[ -n "$OLD" && -d "$OLD/state" ]]; then
  if [[ "$(cat "$OLD/SOURCE" 2>/dev/null)" == "$(basename "$SRC")" ]]; then
    cp -r "$OLD/state" "$DST/"
    cp "$OLD"/v4/s_*.yaml "$DST/v4/" 2>/dev/null || true
    mkdir -p "$DST/team"; cp "$OLD"/team/s_*.yaml "$DST/team/" 2>/dev/null || true
    cp "$OLD/why.py" "$DST/" 2>/dev/null || true
    echo "튜닝 상태 이어받음: $OLD → $DST (step.sh init 하지 말 것, step.sh show 로 확인)"
  else
    echo "원본이 달라 튜닝 상태는 이어받지 않음 (이전: $(cat "$OLD/SOURCE" 2>/dev/null || echo 알수없음)) → step.sh init --force"
  fi
fi
echo "INSTALL OK: $DST  (원본: $(basename "$SRC"))"
echo "예: bash ~/c2_tune/tune_run.sh 1.0 none base   (완주판과 같은 설정)"
