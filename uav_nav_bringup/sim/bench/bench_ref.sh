#!/usr/bin/env bash
# Build a commit of this repository on its own and run the benchmark suite on it.
#
# usage: bench_ref.sh REF [OUT]
#   REF  a commit, branch or tag (fetch it first if it is only on GitHub)
#   OUT  default $BENCH_HOME/results/<commit>-<build type>
# Everything is kept per commit and build type under BENCH_HOME (default
# ~/.cache/uav_nav_bench): a git worktree and its colcon build (about 1.3 GB, built once), and
# the suite's results, so running it again for the same commit only adds the runs that are
# missing (main's baseline is reused for every PR until main moves). Prints OUT as its last
# line.
#
# The stack and its nav.yaml come from REF; the benchmark scripts, the worlds and the PX4
# launcher are these ones, so every commit is measured on the same suite (and an old one,
# from before the benchmark, can be measured too). Needs ROS 2, px4_msgs and the
# rest of the workspace sourced as for run_bench.sh (uav_nav_sitl_tools/env.sh), and colcon.
# Env: BENCH_BUILD_TYPE, the CMake build type (default RelWithDebInfo). It is given to colcon
# here, not left to colcon defaults: those are read only from ~/.colcon/defaults.yaml or a
# colcon_defaults.yaml in the directory colcon runs in (this script's build directory, not
# ~/ros2_ws), and with none the packages build with no optimization at all. Unoptimized, the
# A* planner took 2.5-6 s per route where it takes 70-120 ms, and the stack was measured
# flying a different vehicle from the one that flies.
set -euo pipefail
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
REPO=$(git -C "$HERE" rev-parse --show-toplevel)
SHA=$(git -C "$REPO" rev-parse --verify "$1^{commit}")
BENCH_HOME=${BENCH_HOME:-$HOME/.cache/uav_nav_bench}
BUILD_TYPE=${BENCH_BUILD_TYPE:-RelWithDebInfo}
WS=$BENCH_HOME/ws/$SHA-$BUILD_TYPE
OUT=${2:-$BENCH_HOME/results/$SHA-$BUILD_TYPE}

if [ ! -f "$WS/install/local_setup.bash" ]; then
  echo "== building $(git -C "$REPO" log --oneline -1 "$SHA") in $WS"
  mkdir -p "$WS"
  [ -d "$WS/src" ] || git -C "$REPO" worktree add -q --detach "$WS/src" "$SHA"
  (cd "$WS" && nice colcon build --base-paths src --build-base build --install-base install \
     --cmake-args -DCMAKE_BUILD_TYPE="$BUILD_TYPE" -DBUILD_TESTING=OFF > build.log 2>&1) ||
    { tail -20 "$WS/build.log"; echo "build failed: $WS/build.log"; exit 1; }
fi

mkdir -p "$OUT"
printf '%s (%s)\n' "$(git -C "$REPO" log --oneline -1 "$SHA")" "$BUILD_TYPE" > "$OUT/commit.txt"
(
  set +u
  # shellcheck disable=SC1091
  source "$WS/install/local_setup.bash"
  set -u
  "$HERE/run_suite.sh" "$OUT" "$WS/src/uav_nav_bringup/config/nav.yaml"
)
echo "$OUT"
