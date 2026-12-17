#!/usr/bin/env bash
# 사용: bash ~/c2_tune/tune_run.sh <차선속도 m/s> <v4 yaml 경로 | none> <라벨> [run_c2 옵션...]
#   옵션을 안 주면 --drive --mode AUTO
#   예) bash ~/c2_tune/tune_run.sh 1.0 none base
#       bash ~/c2_tune/tune_run.sh 1.2 none lane12
#       bash ~/c2_tune/tune_run.sh 1.2 ~/c2_tune/v4/g1_fast9000.yaml g1 --drive --mode GAP
# 실행할 때마다 ~/c2_tune_runs.log 에 시각·설정·라벨이 한 줄씩 남는다 (c2_summary.py 가 CSV 와 짝지음).
set -eo pipefail
LS="${1:?차선 속도(m/s)}"; V4="${2:?v4 yaml 경로 또는 none}"; LABEL="${3:?라벨}"; shift 3
export C2_LANE_SPEED="$LS"
V4TXT="(v4 defaults)"
if [[ "$V4" != none ]]; then
  V4="$(realpath "$V4")"; [[ -f "$V4" ]] || { echo "STOP: $V4 없음"; exit 1; }
  export C2_V4_PARAMS="$V4"
  V4TXT="$(grep -vE '^\s*(#|$|/\*\*:|ros__parameters:)' "$V4" | tr -s ' \n' ' ')"
fi
[[ $# -eq 0 ]] && set -- --drive --mode AUTO
GUARD="guard=${C2_HANDOFF_GUARD:-1} reverse=${C2_REVERSE:-0} lane_high=${C2_LANE_HIGH:-0.55}$( (env | grep -E '^C2_(HANDOFF_(MAX_DIFF|TIMEOUT|BLEND_)|REVERSE_)' || true) | tr '\n' ' ' | sed 's/^/ /')"
echo "$(date '+%Y%m%d_%H%M%S') | lane=$LS | v4=$(basename "$V4") $V4TXT | $GUARD | label=$LABEL | args=$*" >> "$HOME/c2_tune_runs.log"
exec bash "$(dirname "$(realpath "$0")")/run_c2.sh" "$@"
