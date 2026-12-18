#!/usr/bin/env bash
# ECLAIR replication demo (headless, CPU-only):
#  1. colcon build of the two ROS 2 packages (language = ECLAIR, evaluative = TAMER baseline)
#  2. ros2 pkg executables + unit check of the advice-shaping update rule
#  3. re-analysis of the bundled user-study logs (Results/), as in Plots.ipynb
# The interactive experiment itself needs an Anki Vector robot, the OpenAI API and a
# human participant and is not run here.
set -eo pipefail
REPO="${ECLAIR_REPO:-/eclair}"
WS="${ECLAIR_WS:-$HOME/eclair_ws}"
# shellcheck disable=SC1091
source /opt/ros/foxy/setup.bash
mkdir -p "$WS/src"
cp -r "$REPO/src/language" "$REPO/src/evaluative" "$WS/src/"
find "$WS/src" -name __pycache__ -prune -exec rm -rf {} +
cd "$WS"
colcon build --parallel-workers 3 --event-handlers console_direct- 2>&1 | tail -n 3
# shellcheck disable=SC1091
source "$WS/install/setup.bash"
echo "[demo] executables:"; ros2 pkg executables language; ros2 pkg executables evaluative
python3 "$REPO/docker/check_shaping.py"
cd "$REPO"
ECLAIR_REPO="$REPO" python3 "$REPO/docker/reanalyze_results.py"
