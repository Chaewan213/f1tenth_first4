#!/usr/bin/env bash
# Jetson 에서 devkit 실행. 우리 워크스페이스를 source 해야 race_msgs(/plan/*) 를 읽을 수 있다.
set -eo pipefail
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
[ -f /opt/ros/humble/setup.bash ] && source /opt/ros/humble/setup.bash
WS="${DEVKIT_WS:-$HOME/skeleton}"
if [ -f "$WS/install/setup.bash" ]; then
  source "$WS/install/setup.bash"
else
  echo "[WARN] $WS/install/setup.bash 없음 → /plan/* 텔레메트리가 빠집니다 (DEVKIT_WS=<워크스페이스> 로 지정)"
fi
# export ROS_DOMAIN_ID=7   # 팀 번호를 쓰면 여기서 지정
exec python3 "$DIR/start_site.py" "$@"
