#!/usr/bin/env bash

set -eo pipefail

source /opt/ros/humble/setup.bash
WORKSPACE="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
source "$WORKSPACE/install/setup.bash"

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-37}"
export ROS_LOCALHOST_ONLY=1

TRIALS="${1:-5}"

RUN_DIR="$WORKSPACE/results/benchmark_$(date +%Y%m%d_%H%M%S)"

mkdir -p "$RUN_DIR"

for ((i=1; i<=TRIALS; i++)); do
    for mode in open_loop feedback; do

        TRIAL_DIR="$RUN_DIR/$mode/trial_$(printf '%02d' "$i")"
        mkdir -p "$TRIAL_DIR"

        echo ""
        echo "===== TRIAL $i/$TRIALS: $mode ====="

        timeout 20s ros2 service call /reset_world \
            std_srvs/srv/Empty "{}"

        sleep 1

        timeout --signal=INT --kill-after=10s 120s \
            ros2 run mobile_autonomy square_controller \
            --ros-args \
            -p use_sim_time:=true \
            -p mode:="$mode" \
            -p "results_dir:=$TRIAL_DIR" \
            2>&1 | tee "$TRIAL_DIR/run.log"

        python3 - "$TRIAL_DIR" <<'PY'
import json
import sys
from pathlib import Path

files = list(Path(sys.argv[1]).glob("*.json"))
assert len(files) == 1, "Missing or duplicate results"

result = json.loads(files[0].read_text())
assert result["status"] == "completed", result
PY

    done
done

echo ""
echo "Benchmark completed."
echo "Results saved to $RUN_DIR"

