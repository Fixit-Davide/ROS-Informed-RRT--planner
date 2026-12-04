#!/usr/bin/env bash
# Run the benchmark suite (suite.txt) into OUT/<world>, several runs at a time.
#
# usage: run_suite.sh OUT PARAMS [SUITE]
#   OUT     a directory for this configuration (one subdirectory per world)
#   PARAMS  the stack's parameter file, as for run_bench.sh
#   SUITE   default: suite.txt next to this script
# Env: BENCH_SLOTS, how many runs fly at once (default 3; run_one.sh isolates them). One run
# takes about 6 of this machine's 24 cores: more slots than the cores allow slow the
# simulation below real time, which each run's "rtf" shows and compare.py warns about.
#
# Resumes: a run that has a result is not run again, so running the suite again finishes an
# interrupted one, and a larger count in SUITE tops it up. A run the simulation broke
# (run_one.sh exit 3, OUT/<world>/infra.jsonl) goes back on the queue, twice at most. Runs are given out in the suite's
# order (the longest worlds first, so the slots finish at about the same time). Compare two
# configurations with compare.py.
set -uo pipefail
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
OUT=$1; SUITE=${3:-$HERE/suite.txt}
SLOTS=${BENCH_SLOTS:-3}
mkdir -p "$OUT"
OUT=$(realpath "$OUT")

# The queue: one line per missing run, "tries world tag bench-args".
QUEUE=$OUT/.queue
: > "$QUEUE"
while read -r world runs args; do
  case "$world" in ''|'#'*) continue ;; esac
  mkdir -p "$OUT/$world"
  sed 's/on_goal_reached: land/on_goal_reached: hover/' "$2" > "$OUT/$world/params.yaml"
  have=0
  for i in $(seq "$runs"); do
    tag=$(printf 'run_%03d' "$i")
    if grep -q "\"tag\": \"$tag\"" "$OUT/$world/results.jsonl" 2>/dev/null; then
      have=$((have + 1))
    else
      rm -f "$OUT/$world/$tag".*     # a run cut short: start it over
      echo "0 $world $tag $args" >> "$QUEUE"
    fi
  done
  echo "== $world: $have of $runs runs done"
done < "$SUITE"
echo "== $(grep -c . "$QUEUE") runs to fly, $SLOTS at a time"

worker() {   # worker SLOT: takes runs off the queue until it is empty
  local slot=$1 job tries world tag args rc
  while true; do
    job=$(flock "$QUEUE.lock" sh -c 'head -n 1 "$1"; sed -i 1d "$1"' _ "$QUEUE")
    [ -z "$job" ] && return 0
    read -r tries world tag args <<< "$job"
    echo "== slot $slot: $world $tag"
    # shellcheck disable=SC2086  # args are bench.py's arguments, split on purpose
    "$HERE/run_one.sh" "$slot" "$OUT/$world" "$world" "$OUT/$world/params.yaml" "$tag" $args \
      < /dev/null | tail -1
    rc=${PIPESTATUS[0]}
    if [ "$rc" = 3 ] && [ "$tries" -lt 2 ]; then
      echo "== slot $slot: $world $tag broken by the simulation, queued again"
      flock "$QUEUE.lock" sh -c 'printf "%s\n" "$1" >> "$2"' _ \
        "$((tries + 1)) $world $tag $args" "$QUEUE"
    fi
  done
}
for s in $(seq 0 $((SLOTS - 1))); do
  worker "$s" &
  sleep 20   # PX4 and Gazebo start one after the other: they load the most then
done
wait
rm -f "$QUEUE" "$QUEUE.lock"
