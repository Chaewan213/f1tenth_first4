#!/usr/bin/env bash
# c2 주행 실시간 보기 실행 (Jetson). 어떤 주행 코드든 띄운 뒤 새 창에서:
#   bash ~/c2_viz/c2_viz.sh            → 브라우저 http://<Jetson IP>:8090
#   (자동으로 ~/c2_viz_rec/ 에 저장, 끄려면 --no-record)
# 옵션은 python3 ~/c2_viz/c2_viz.py --help
set -eo pipefail
source /opt/ros/humble/setup.bash
for workspace in f1tenth_ws ydlidar_ws; do
    setup="$HOME/$workspace/install/setup.bash"
    if [[ -r "$setup" ]]; then source "$setup"; fi
done
source "$HOME/skeleton/install/setup.bash"
exec python3 "$(dirname "$(realpath "$0")")/c2_viz.py" "$@"
