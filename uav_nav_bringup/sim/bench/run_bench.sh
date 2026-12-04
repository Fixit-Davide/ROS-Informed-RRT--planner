#!/usr/bin/env bash
# Benchmark one configuration on one world: N fresh SITL runs one after the other (PX4 +
# Gazebo headless, the stack), each flying the world's tour with bench.py (run_one.sh); one
# result line per run in OUT/results.jsonl, logs in OUT/. For a whole suite, several at a
# time, use run_suite.sh.
#
# usage: run_bench.sh OUT WORLD PARAMS N [bench.py args...]
#   OUT     a directory for this configuration (results are appended: run it again for more)
#   WORLD   a world in ../worlds (dynamic_field: its .json has the tour; others need --goals)
#   PARAMS  the stack's parameter file (e.g. ../../config/nav.yaml or a copy with changes);
#           copied to OUT/params.yaml with on_goal_reached: hover (a tour lands only at its end)
#   N       runs
# Env: BENCH_SLOT (default 0), the slot the runs use (run_one.sh). Needs ROS 2 and this
# workspace sourced (each run starts its own Zenoh router); PX4_DIR as for run_px4_sitl.sh.
# A run the simulation broke is not retried here (run_suite.sh does): run it again.
# Summarise with summarize.py OUT [OUT2 ...].
set -uo pipefail
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
OUT=$1; WORLD=$2; N=$4
mkdir -p "$OUT"
OUT=$(realpath "$OUT")
sed 's/on_goal_reached: land/on_goal_reached: hover/' "$3" > "$OUT/params.yaml"
shift 4

next=1
for _ in $(seq "$N"); do
  # The first run number not in the directory yet (logs of a run cut short included).
  while ls "$OUT/$(printf 'run_%03d' "$next")".* > /dev/null 2>&1; do next=$((next + 1)); done
  tag=$(printf 'run_%03d' "$next")
  echo "== $OUT/$tag"
  "$HERE/run_one.sh" "${BENCH_SLOT:-0}" "$OUT" "$WORLD" "$OUT/params.yaml" "$tag" "$@"
done
