#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/humble/setup.bash
for workspace in f1tenth_ws ydlidar_ws; do
    setup="$HOME/$workspace/install/setup.bash"
    if [[ -r "$setup" ]]; then
        source "$setup"
    fi
done
source "$HOME/skeleton/install/setup.bash"
exec "$HOME/venvs/lane_onnx/bin/python" "$(dirname "$(realpath "$0")")/run_c2.py" "$@"
