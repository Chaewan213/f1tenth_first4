#!/bin/bash
set -eo pipefail
src="$HOME/C2_V5_trial.krNuky"
cd "$(dirname "$0")"
dest=$(mktemp -d "$HOME/C2_V5_switch3.XXXXXX")
echo "TEST_DIR=$dest"
cp -L "$src"/*.py "$src"/*.sh "$src"/*.yaml "$dest/"
cp switch3.py test_switch3.py patch_router.py "$dest/"
cd "$dest"
python3 patch_router.py
cmp fast_disparity_node_v5.py "$HOME/fast_disparity_node_v5.py"
cmp trial_camera.py "$src/trial_camera.py"
bash run_c2.sh --mode AUTO --preflight-only
