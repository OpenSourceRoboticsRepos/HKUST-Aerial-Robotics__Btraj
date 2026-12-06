#!/bin/bash
# Headless Btraj random-forest simulation demo (see Dockerfile header).
set -o pipefail
source /ws/devel/setup.bash
PORT=${ROS_MASTER_PORT:-11460}
export ROS_MASTER_URI=http://localhost:${PORT} ROS_HOSTNAME=localhost
export OUT=${OUT:-/out}; mkdir -p "$OUT"
echo "[demo] Btraj headless simulation, ROS master port ${PORT}, QP solver: OSQP via MOSEK-API shim"
echo "[demo] solver library: $(ldd /ws/devel/lib/bezier_planer/b_traj_node | grep mosek)"
# demo_runner is required="true": roslaunch shuts down when it has flown all goals
timeout ${DEMO_TIMEOUT:-900} roslaunch -p ${PORT} \
    $(rospack find bezier_planer)/docker/launch/headless_sim.launch is_use_fm:=${IS_USE_FM:-true} 2>&1 \
  | tee "$OUT/demo.log"
python $(rospack find bezier_planer)/docker/summarize.py "$OUT/demo.log" "$OUT/runner.json"
