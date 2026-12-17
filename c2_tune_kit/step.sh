#!/usr/bin/env bash
# c2 튜닝 단계 도우미 — "지금 채택된 설정"에서 값 하나만 바꾼 후보를 만들고, 점검·주행·채택을 기록한다.
#
#   bash ~/c2_tune/step.sh init                      처음 한 번: 채택 설정 = 설치 원본 그대로 (차선 1.0, v4 기본값, 팀 yaml 원본)
#   bash ~/c2_tune/step.sh show                      지금 채택된 설정과 결정 기록
#   bash ~/c2_tune/step.sh prep <라벨> [변경...]      후보 만들기 + 점검(preflight)
#        변경:  lane=1.2                            차선 속도 상한
#               lane_high=0.5                       장애물→차선 전환에 필요한 차선 신뢰도 (기본 0.55)
#               v4.<키>=<값>                         v4 파라미터 (예: v4.fast_erpm=9000)
#               team.<노드>.<키>=<값>                 팀 yaml (예: team.tracker.a_lat_max=4.0)
#   bash ~/c2_tune/step.sh run <라벨>                 후보로 주행 (RB 유지 3바퀴 → RB 놓고 Ctrl+C)
#   bash ~/c2_tune/step.sh sum                        방금 주행 요약
#   bash ~/c2_tune/step.sh ok <라벨> "<메모>"          채택: 이후 단계는 이 설정에서 출발
#   bash ~/c2_tune/step.sh no <라벨> "<메모>"          불채택: 채택 설정 그대로
#   bash ~/c2_tune/step.sh mark safe                  지금 채택 설정을 '안전 세트'로 표시 (final 에서 사용)
#   bash ~/c2_tune/step.sh final                      시연 명령 2줄(안전·고속)을 화면과 ~/c2_tune/DEMO.md 에
set -eo pipefail
T="$HOME/c2_tune"
S="$T/state"
TEAM_DEFAULT="$HOME/skeleton/src/f1tenth_first4/f1tenth_first4/race_bringup/config/race_params_lane_model.yaml"
mkdir -p "$S" "$T/v4" "$T/team"

die() { echo "STOP: $*" >&2; exit 1; }
need_current() { [[ -f "$S/current.env" ]] || die "먼저 bash ~/c2_tune/step.sh init"; }
load() { # $1 = env 파일 → LS V4 TEAM LH
  [[ -f "$1" ]] || die "없음: $1"
  LH=""
  # shellcheck disable=SC1090
  source "$1"
}
save() { # $1 = 파일, LS V4 TEAM 저장
  printf 'LS=%q\nV4=%q\nTEAM=%q\nLH=%q\n' "$LS" "$V4" "$TEAM" "$LH" > "$1"
}
label_ok() { [[ "$1" =~ ^[A-Za-z0-9_]+$ ]] || die "라벨은 영문·숫자·_ 만: '$1'"; }
v4_txt() { [[ "$1" == none ]] && echo "v4 기본값" || grep -vE '^\s*(#|$|/\*\*:|ros__parameters:)' "$1" | sed 's/^ *//' | tr '\n' ' '; }
print_set() { # 제목
  echo "[$1] 차선 속도 상한 $LS m/s"
  echo "       v4: $(v4_txt "$V4")"
  echo "       팀 yaml: $TEAM"
  echo "       차선 전환 신뢰도 기준: ${LH:-0.55 (기본)}"
}
log() { echo "$(date '+%m-%d %H:%M') | $*" >> "$S/decisions.log"; }

cmd="${1:-}"; shift || true
case "$cmd" in
init)
  [[ -f "$S/current.env" && "${1:-}" != --force ]] && die "이미 init 됨 (처음부터 다시: step.sh init --force)"
  [[ -f "$TEAM_DEFAULT" ]] || die "팀 yaml 없음: $TEAM_DEFAULT"
  LS=1.0; V4=none; TEAM="$TEAM_DEFAULT"; LH=""
  save "$S/current.env"
  log "init: 원본 $(cat "$T/SOURCE" 2>/dev/null) 설정 (차선 1.0, v4 기본값, 팀 yaml 원본)"
  print_set "채택"
  ;;

show)
  need_current; load "$S/current.env"; print_set "채택"
  echo; echo "결정 기록:"; cat "$S/decisions.log" 2>/dev/null || echo "  (없음)"
  ;;

prep)
  need_current
  L="${1:?라벨}"; shift; label_ok "$L"
  load "$S/current.env"
  v4_changes=(); team_changes=()
  for c in "$@"; do
    case "$c" in
      lane_high=*) LH="${c#lane_high=}"
              python3 -c "import sys; v=float(sys.argv[1]); sys.exit(0 if 0.31<=v<=0.95 else 1)" "$LH" \
                || die "lane_high 는 0.31~0.95: $LH" ;;
      lane=*) LS="${c#lane=}"
              python3 -c "import sys; v=float(sys.argv[1]); sys.exit(0 if 0.5<=v<=2.0 else 1)" "$LS" \
                || die "lane 는 0.5~2.0: $LS" ;;
      v4.*=*) v4_changes+=("${c#v4.}") ;;
      team.*=*) team_changes+=("${c#team.}") ;;
      *) die "알 수 없는 변경: $c (lane=, lane_high=, v4.키=, team.노드.키=)" ;;
    esac
  done
  if ((${#v4_changes[@]})); then
    NEW="$T/v4/s_$L.yaml"; rm -f "$NEW"
    python3 "$T/yset.py" v4 "$V4" "$NEW" "${v4_changes[@]}"
    V4="$NEW"
    # boost_front_dist 는 brake_start_dist 보다 작아야 함 (감속 시작 > 가속 복귀)
    python3 - "$V4" "$HOME/fast_disparity_node_v4.py" <<'PY' || die "boost_front_dist 는 brake_start_dist 보다 작아야 함"
import re, sys, yaml
d = dict(re.findall(r'"(brake_start_dist|boost_front_dist)":\s*([0-9.]+)', open(sys.argv[2]).read()))
p = (yaml.safe_load(open(sys.argv[1])) or {}).get('/**', {}).get('ros__parameters', {})
brake = float(p.get('brake_start_dist', d['brake_start_dist'])); boost = float(p.get('boost_front_dist', d['boost_front_dist']))
print(f'  확인: brake_start_dist {brake} > boost_front_dist {boost}')
sys.exit(0 if boost < brake else 1)
PY
  fi
  if ((${#team_changes[@]})); then
    NEW="$T/team/s_$L.yaml"; rm -f "$NEW"
    python3 "$T/yset.py" team "$TEAM" "$NEW" "${team_changes[@]}"
    TEAM="$NEW"
  fi
  save "$S/cand_$L.env"
  print_set "후보 $L"
  echo; echo "== 점검 (VEHICLE PREFLIGHT PASS 와 PREFLIGHT PASS 가 나와야 함)"
  if [[ -n "$LH" ]]; then export C2_LANE_HIGH="$LH"; fi
  bash "$T/tune_run.sh" "$LS" "$V4" "${L}_pre" --drive --mode AUTO --camera-params "$TEAM" --preflight-only
  echo; echo "다음: bash ~/c2_tune/step.sh run $L"
  ;;

run)
  need_current
  L="${1:?라벨}"; label_ok "$L"; load "$S/cand_$L.env"
  print_set "주행 $L"
  echo "RB 를 누르고 유지 → 3바퀴 → RB 놓기 → Ctrl+C. 끝나면: bash ~/c2_tune/step.sh sum"
  if [[ -n "$LH" ]]; then export C2_LANE_HIGH="$LH"; fi
  bash "$T/tune_run.sh" "$LS" "$V4" "$L" --drive --mode AUTO --camera-params "$TEAM"
  ;;

sum)
  python3 "$T/c2_summary.py" -n "${1:-1}"
  ;;

ok)
  need_current
  L="${1:?라벨}"; label_ok "$L"; [[ -f "$S/cand_$L.env" ]] || die "후보 없음: $L (prep 먼저)"
  cp "$S/cand_$L.env" "$S/current.env"; load "$S/current.env"
  log "채택 $L | 차선 $LS | 전환기준 ${LH:-0.55} | v4: $(v4_txt "$V4")| 팀: $(basename "$TEAM") | ${2:-}"
  print_set "채택"
  ;;

no)
  need_current
  L="${1:?라벨}"; label_ok "$L"
  log "불채택 $L | ${2:-}"
  load "$S/current.env"; print_set "채택 (그대로)"
  ;;

mark)
  need_current
  M="${1:?이름 (예: safe)}"; label_ok "$M"
  cp "$S/current.env" "$S/mark_$M.env"; load "$S/mark_$M.env"
  log "표시 $M | 차선 $LS | 전환기준 ${LH:-0.55} | v4: $(v4_txt "$V4")| 팀: $(basename "$TEAM")"
  print_set "표시 $M"
  ;;

final)
  need_current
  cmd_of() { echo "${LH:+C2_LANE_HIGH=$LH }bash ~/c2_tune/tune_run.sh $LS $V4 $1 --drive --mode AUTO --camera-params $TEAM"; }
  if [[ -f "$S/mark_safe.env" ]]; then
    load "$S/mark_safe.env"; SAFE_CMD="$(cmd_of safe)"; SAFE_V4="$(v4_txt "$V4")"; SAFE_TXT="step.sh mark safe 로 표시한 설정"
  else
    SAFE_CMD="bash ~/c2_tune/tune_run.sh 1.0 none safe --drive --mode AUTO"; SAFE_V4="v4 기본값"
    SAFE_TXT="설치 원본 $(cat "$T/SOURCE" 2>/dev/null) 그대로 (mark safe 안 함)"
  fi
  load "$S/current.env"
  {
    echo "# 시연 명령 ($(date '+%Y-%m-%d %H:%M'))"
    echo "차량·카메라 창을 띄운 뒤 한 가지만 실행. 각각 --preflight-only 로 먼저 점검."
    echo
    echo "안전 세트 ($SAFE_TXT):"
    echo "    $SAFE_CMD"
    echo "    v4: $SAFE_V4"
    echo
    echo "고속 세트 (채택 누적):"
    echo "    $(cmd_of fast)"
    echo "    v4: $(v4_txt "$V4")"
    echo
    echo "결정 기록:"
    sed 's/^/    /' "$S/decisions.log"
  } | tee "$T/DEMO.md"
  ;;

*)
  sed -n '2,16p' "$0"; exit 1 ;;
esac
