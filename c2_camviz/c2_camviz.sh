#!/usr/bin/env bash
# c2 카메라(차선) 주행 실시간 보기. 사용: bash ~/c2_camviz/c2_camviz.sh [--no-record] [--rate 5]
source /opt/ros/humble/setup.bash
[ -f "$HOME/f1tenth_ws/install/setup.bash" ] && source "$HOME/f1tenth_ws/install/setup.bash"
[ -f "$HOME/skeleton/install/setup.bash" ] && source "$HOME/skeleton/install/setup.bash"
cd "$(dirname "$0")" || exit 1
exec python3 c2_camviz.py "$@"
