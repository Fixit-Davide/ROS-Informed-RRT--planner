#!/usr/bin/env bash
# One benchmark run in a slot of its own: PX4 + Gazebo (headless) and the stack, the tour
# flown with bench.py, everything stopped again; one result line appended to
# OUT/results.jsonl, the run's logs and trace in OUT/TAG.*.
#
# usage: run_one.sh SLOT OUT WORLD PARAMS TAG [bench.py args...]
#   SLOT    0, 1, 2, ...: runs in different slots can fly at the same time. A slot has its own
#           Gazebo (GZ_PARTITION uav_bench_SLOT), PX4 instance (-i SLOT: its own ports and
#           rootfs/SLOT), ROS domain (BENCH_DOMAIN_BASE + SLOT, default 40 + SLOT, for the
#           stack and PX4's Zenoh bridge alike) and Zenoh router (one per run, on port
#           BENCH_ZENOH_PORT_BASE + SLOT, default 7460 + SLOT): the slots share nothing. With
#           one router for all slots, a slot starting or stopping now and then broke another
#           slot's sessions ("Received Data for unknown expr_id", PX4's link to the stack lost).
#           Every process a run starts carries UAV_BENCH_SLOT=SLOT in its environment, and
#           the slot is stopped by that mark, not by program name: other slots, and other
#           simulations on the machine, are left alone.
#   OUT     the configuration's directory; PARAMS is used as it is (run_bench.sh and
#           run_suite.sh pass a copy that hovers at each goal)
#   WORLD   a world in ../worlds (with a .json: its tour; otherwise give --goals)
#   TAG     the run's name, e.g. run_007
# Env: PX4_DIR (default ~/PX4-Autopilot), BENCH_SPEED (PX4_SIM_SPEED_FACTOR, default 1: see
# the README before raising it). Needs ROS 2 and this workspace sourced (not rmw_zenohd: each
# run starts its own).
#
# A run the simulation broke (a Zenoh session error in the stack's or bench.py's log) is not
# a result of the stack: its line goes to OUT/infra.jsonl, its logs are kept as
# OUT/infra_TAG_TIME.*, and the script exits with 3 (run_suite.sh flies it again).
set -uo pipefail
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
SIM=$(dirname "$HERE")
SLOT=$1; OUT=$2; WORLD=$3; PARAMS=$4; TAG=$5
shift 5
PX4_DIR=${PX4_DIR:-$HOME/PX4-Autopilot}
DOMAIN=$(( ${BENCH_DOMAIN_BASE:-40} + SLOT ))
ZPORT=$(( ${BENCH_ZENOH_PORT_BASE:-7460} + SLOT ))
if [ -f "$SIM/worlds/$WORLD.json" ]; then W="$SIM/worlds/$WORLD.json"; else W="$SIM/worlds/$WORLD.sdf"; fi
# The slot's environment, for every process of the run (not for this script: the mark is
# how stop_slot finds what to stop, and it must not find this shell).
# PX4 gives instance i the system id i + 1, and the stack commands system 1
# (controller_server px4.target_system): every slot's PX4 is system 1, in a domain of its own.
# The slot's Zenoh router: ROS sessions connect to it (ZENOH_CONFIG_OVERRIDE, rmw_zenoh), and
# so does PX4 (PX4_ZENOH_LOCATOR, px4-rc.zenoh). No multicast scouting, so slots cannot find
# each other's routers.
ZLOC="tcp/127.0.0.1:$ZPORT"
SLOT_ENV=(UAV_BENCH_SLOT="$SLOT" GZ_PARTITION="uav_bench_$SLOT" ROS_DOMAIN_ID="$DOMAIN"
          PX4_PARAM_ZENOH_DOMAIN_ID="$DOMAIN" PX4_PARAM_MAV_SYS_ID=1
          ZENOH_CONFIG_OVERRIDE="connect/endpoints=[\"$ZLOC\"];scouting/multicast/enabled=false"
          PX4_ZENOH_LOCATOR="$ZLOC")
[ -n "${BENCH_SPEED:-}" ] && SLOT_ENV+=(PX4_SIM_SPEED_FACTOR="$BENCH_SPEED")

slot_pids() {   # the processes of this slot, by the mark in their environment
  grep -lzx "UAV_BENCH_SLOT=$SLOT" /proc/[0-9]*/environ 2>/dev/null | cut -d/ -f3
}
wait_gone() {   # wait_gone SECONDS PID...: until they have all exited, at most SECONDS
  local end=$((SECONDS + $1)); shift
  while [ $SECONDS -lt $end ]; do
    local alive=0
    for p in "$@"; do kill -0 "$p" 2>/dev/null && alive=1; done
    [ $alive = 0 ] && return 0
    sleep 0.2
  done
  return 1
}
stop_slot() {
  # The launch first, with SIGINT, so the stack shuts down as it would by hand; then the rest.
  local launch
  launch=$(for p in $(slot_pids); do
             tr '\0' ' ' < "/proc/$p/cmdline" 2>/dev/null | grep -q 'ros2 launch' && echo "$p"
           done)
  if [ -n "$launch" ]; then
    # shellcheck disable=SC2086
    kill -INT $launch 2>/dev/null; wait_gone 10 $launch
  fi
  local rest
  rest=$(slot_pids)
  [ -z "$rest" ] && return 0
  # shellcheck disable=SC2086
  kill -TERM $rest 2>/dev/null; wait_gone 5 $rest && return 0
  # shellcheck disable=SC2046
  kill -KILL $(slot_pids) 2>/dev/null; sleep 0.5
}

count() { grep -cE "$1" "$2" || true; }

# PX4 keeps the locator in the instance's rootfs (zenoh config net): put back what was there
# when the script exits, so a simulation started by hand on this instance finds the usual
# router (a locator a killed run left behind is not put back: PX4 then writes its default).
NET=$PX4_DIR/build/px4_sitl_default/rootfs/$SLOT/fs/zenoh/net.txt
net_saved=$(grep -v ":$ZPORT\$" "$NET" 2>/dev/null || true)
restore_net() {
  if [ -n "$net_saved" ]; then printf '%s\n' "$net_saved" > "$NET"; else rm -f "$NET"; fi
}
trap restore_net EXIT

stop_slot
mkdir -p "$OUT"
env "${SLOT_ENV[@]}" \
  ZENOH_CONFIG_OVERRIDE="listen/endpoints=[\"$ZLOC\"];scouting/multicast/enabled=false" \
  nohup "$(ros2 pkg prefix rmw_zenoh_cpp)/lib/rmw_zenoh_cpp/rmw_zenohd" > "$OUT/$TAG.zenohd.log" 2>&1 &
for _ in $(seq 100); do ss -ltn | grep -q "127.0.0.1:$ZPORT " && break; sleep 0.1; done
(cd "$SIM" && env "${SLOT_ENV[@]}" PX4_GZ_WORLD="$WORLD" HEADLESS=1 \
   nohup ./run_px4_sitl.sh -d -i "$SLOT" > "$OUT/$TAG.px4.log" 2>&1 &)
for _ in $(seq 360); do grep -q 'Ready for takeoff' "$OUT/$TAG.px4.log" && break; sleep 0.5; done
# A parameter file may have left a draining battery in the instance's rootfs: not here.
(cd "$PX4_DIR/build/px4_sitl_default" && \
   env "${SLOT_ENV[@]}" bin/px4-param --instance "$SLOT" reset SIM_BAT_DRAIN SIM_BAT_MIN_PCT) \
   >> "$OUT/$TAG.px4.log" 2>&1
env "${SLOT_ENV[@]}" nohup ros2 launch uav_nav_bringup bringup.launch.py use_sim_time:=true \
  auto_arm:=true gz_bridge:=true params_file:="$PARAMS" > "$OUT/$TAG.stack.log" 2>&1 &
for _ in $(seq 240); do grep -q 'hovering' "$OUT/$TAG.stack.log" && break; sleep 0.5; done
sleep 3
setup_ok=$(count 'hovering' "$OUT/$TAG.stack.log")
S="$OUT/$TAG.stack.log"
env "${SLOT_ENV[@]}" timeout -k 20 1200 python3 "$HERE/bench.py" "$W" --trace "$OUT/$TAG.trace.csv" "$@" \
  > "$OUT/$TAG.bench.log" 2>&1 &
bench=$!
# A stack process that died ends the tour: the run is a crash, not a wait for the timeout.
while kill -0 "$bench" 2>/dev/null; do
  if grep -q 'process has died' "$S"; then
    sleep 2
    pkill -KILL -P "$bench" 2>/dev/null
    break
  fi
  sleep 1
done
wait "$bench" 2>/dev/null
# Stack events before the shutdown (what dies during the shutdown does not count).
died=$(count 'process has died' "$S")
infra=$(cat "$S" "$OUT/$TAG.bench.log" 2>/dev/null | grep -c 'unknown expr_id' || true)
stop_slot
died_at_exit=$(( $(count 'process has died' "$S") - died ))
run=$(grep '"run"' "$OUT/$TAG.bench.log" | tail -1)
[ -z "$run" ] && run='{"run": null}'
line=$(python3 - "$TAG" "$setup_ok" "$died" "$died_at_exit" "$run" "$SLOT" "$infra" \
  "$(count 'Path blocked [0-9.]+ m' "$S")" "$(count 'Path blocked [0-9.]+ m ahead by a moving' "$S")" \
  "$(count 'REPLANNING' "$S")" "$(count 'RECOVERY:' "$S")" "$(count 'No path' "$S")" \
  "$(count 'Moving object coming' "$S")" "$(count 'Safety filter:' "$S")" \
  "$(count 'Safety filter:.*infeasible' "$S")" "$(count 'unseen space' "$S")" "$S" <<'EOF'
import json, re, statistics, sys
a = sys.argv[1:]
# The map server's time per lidar scan (its periodic log): how busy the machine kept the stack.
ms = [float(v) for v in re.findall(r'per scan ([0-9.]+) ms insert', open(a.pop()).read())]
keys = ['blocks', 'blocks_by_moving', 'replans', 'recoveries', 'no_path', 'dodges',
        'filter_episodes', 'filter_infeasible', 'unseen_slowdowns']
r = {'tag': a[0], 'setup_ok': int(a[1]) > 0, 'died': int(a[2]), 'died_at_exit': int(a[3]),
     **json.loads(a[4]), 'slot': int(a[5]), 'infra': int(a[6]) > 0,
     **{k: int(v) for k, v in zip(keys, a[7:])},
     'map_insert_ms': round(statistics.median(ms), 1) if ms else None}
print(json.dumps(r))
EOF
)
# Runs in other slots may finish at the same moment.
if [ "$infra" -gt 0 ]; then
  flock "$OUT/results.jsonl.lock" sh -c 'printf "%s\n" "$1" >> "$2"' _ "$line" "$OUT/infra.jsonl"
  stamp=$(date +%Y%m%d-%H%M%S)
  for f in "$OUT/$TAG".*; do mv "$f" "$OUT/infra_${TAG}_$stamp.${f#"$OUT/$TAG".}"; done
  echo "$line"
  exit 3
fi
flock "$OUT/results.jsonl.lock" sh -c 'printf "%s\n" "$1" >> "$2"' _ "$line" "$OUT/results.jsonl"
echo "$line"
