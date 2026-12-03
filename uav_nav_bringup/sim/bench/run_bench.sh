#!/usr/bin/env bash
# Benchmark one configuration: N fresh SITL runs (PX4 + Gazebo headless, the stack), each flying
# the world's tour with bench.py; one result line per run in OUT/results.jsonl, logs in OUT/.
#
# usage: run_bench.sh OUT WORLD PARAMS N [bench.py args...]
#   OUT     a directory for this configuration (results are appended: run it again for more)
#   WORLD   a world in ../worlds (dynamic_field: its .json has the tour; others need --goals)
#   PARAMS  the stack's parameter file (e.g. ../../config/nav.yaml or a copy with changes);
#           copied to OUT/params.yaml with on_goal_reached: hover (a tour lands only at its end)
#   N       runs
# Needs ROS 2, this workspace and rmw_zenohd as for run_px4_sitl.sh; PX4_DIR as there.
# Summarise with summarize.py OUT [OUT2 ...].
set -uo pipefail
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
SIM=$(dirname "$HERE")
OUT=$1; WORLD=$2; N=$4
PX4_DIR=${PX4_DIR:-$HOME/PX4-Autopilot}
mkdir -p "$OUT"
OUT=$(realpath "$OUT")
PARAMS="$OUT/params.yaml"
sed 's/on_goal_reached: land/on_goal_reached: hover/' "$3" > "$PARAMS"
shift 4
if [ -f "$SIM/worlds/$WORLD.json" ]; then W="$SIM/worlds/$WORLD.json"; else W="$SIM/worlds/$WORLD.sdf"; fi

# Stops what one run started. The [x] keeps a pattern from matching a command line that holds
# the pattern itself; any other process whose command line names these programs (a shell that
# started this script with "component_container" in its command, say) is stopped too.
stop_all() {
  pkill -INT -f '[r]os2 launch uav_nav_bringup' ; sleep 4
  pkill -TERM -f '[c]omponent_container|[r]obot_state_publisher|[D]ronePoseExecutable|[p]arameter_bridge|[g]z_sensor_bridge|[l]ifecycle_manager'
  pkill -TERM -f '[b]in/px4 -d'; sleep 3; pkill -KILL -f '[b]in/px4 -d'
  pkill -KILL -f '[c]omponent_container'; pkill -f '[g]z-sim-main|[g]z sim'; sleep 2
}

count() { grep -cE "$1" "$2" || true; }

start=1; [ -f "$OUT/results.jsonl" ] && start=$(( $(wc -l < "$OUT/results.jsonl") + 1 ))
for i in $(seq "$start" $((start + N - 1))); do
  tag=$(printf 'run_%03d' "$i")
  echo "== $OUT/$tag"
  stop_all > /dev/null 2>&1
  (cd "$SIM" && PX4_GZ_WORLD=$WORLD HEADLESS=1 nohup ./run_px4_sitl.sh -d > "$OUT/$tag.px4.log" 2>&1 &)
  for _ in $(seq 180); do grep -q 'Ready for takeoff' "$OUT/$tag.px4.log" && break; sleep 1; done
  # The parameter file may set a draining battery for the return-home tests: not here.
  (cd "$PX4_DIR/build/px4_sitl_default" && bin/px4-param reset SIM_BAT_DRAIN SIM_BAT_MIN_PCT) >> "$OUT/$tag.px4.log" 2>&1
  nohup ros2 launch uav_nav_bringup bringup.launch.py use_sim_time:=true auto_arm:=true \
    gz_bridge:=true params_file:="$PARAMS" > "$OUT/$tag.stack.log" 2>&1 &
  for _ in $(seq 120); do grep -q 'hovering' "$OUT/$tag.stack.log" && break; sleep 1; done
  sleep 3
  setup_ok=$(count 'hovering' "$OUT/$tag.stack.log")
  timeout 1200 python3 "$HERE/bench.py" "$W" --trace "$OUT/$tag.trace.csv" "$@" > "$OUT/$tag.bench.log" 2>&1
  # Stack events before the shutdown (what dies during the shutdown does not count).
  S="$OUT/$tag.stack.log"
  died=$(count 'process has died' "$S")
  stop_all > /dev/null 2>&1
  died_at_exit=$(( $(count 'process has died' "$S") - died ))
  run=$(grep '"run"' "$OUT/$tag.bench.log" | tail -1)
  [ -z "$run" ] && run='{"run": null}'
  python3 - "$tag" "$setup_ok" "$died" "$died_at_exit" "$run" \
    "$(count 'Path blocked [0-9.]+ m' "$S")" "$(count 'Path blocked [0-9.]+ m ahead by a moving' "$S")" \
    "$(count 'REPLANNING' "$S")" "$(count 'RECOVERY:' "$S")" "$(count 'No path' "$S")" \
    "$(count 'Moving object coming' "$S")" "$(count 'Safety filter:' "$S")" \
    "$(count 'Safety filter:.*infeasible' "$S")" "$(count 'unseen space' "$S")" \
    >> "$OUT/results.jsonl" <<'EOF'
import json, sys
a = sys.argv[1:]
keys = ['blocks', 'blocks_by_moving', 'replans', 'recoveries', 'no_path', 'dodges',
        'filter_episodes', 'filter_infeasible', 'unseen_slowdowns']
r = {'tag': a[0], 'setup_ok': int(a[1]) > 0, 'died': int(a[2]), 'died_at_exit': int(a[3]),
     **json.loads(a[4]), **{k: int(v) for k, v in zip(keys, a[5:])}}
print(json.dumps(r))
EOF
  tail -1 "$OUT/results.jsonl"
done
