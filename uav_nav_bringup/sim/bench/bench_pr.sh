#!/usr/bin/env bash
# Benchmark a pull request against its base branch and pass or fail it (gate.yaml).
#
# usage: bench_pr.sh PR [--post] [--force]       one pull request (its number)
#        bench_pr.sh --open [--post] [--force]   every open pull request with no report yet
#   --post   add the report to the pull request as a comment (gh pr comment)
#   --force  benchmark it even when it changes nothing the vehicle runs (see SKIP below)
#
# Builds and runs the suite on the base branch's head and on the PR's head with
# bench_ref.sh (cached per commit: the base's runs serve every PR until it moves), then
# compare.py writes $BENCH_HOME/reports/pr<N>-<head>.md. Exits 1 when the gate fails.
# Needs gh logged in to the repository, and what bench_ref.sh needs. One suite is about
# 35 min with 3 slots, so a new PR on an unchanged base takes about that; run it under nohup.
set -euo pipefail
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
REPO=$(git -C "$HERE" rev-parse --show-toplevel)
BENCH_HOME=${BENCH_HOME:-$HOME/.cache/uav_nav_bench}
export BENCH_HOME
mkdir -p "$BENCH_HOME/reports"

# Changes that leave what the vehicle runs as it is: a PR that touches only these is not
# flown (its report says so). Extended regular expressions on paths from the repository root.
SKIP=('\.md$' '^docs/' '/test/' '^\.github/' '^uav_nav_bringup/sim/bench/'
      '^uav_nav_bringup/sim/(worlds/|make_[a-z_]+\.py$|sdf_parts\.py$)' '\.rviz$')

post=false
force=false
args=()
for a in "$@"; do
  case "$a" in --post) post=true ;; --force) force=true ;; *) args+=("$a") ;; esac
done
[ ${#args[@]} -eq 1 ] || { sed -n '2,13p' "$0"; exit 2; }

bench_one() {
  local pr=$1 head base base_sha report out_b out_c status
  read -r head base < <(cd "$REPO" && gh pr view "$pr" --json headRefOid,baseRefName \
    -q '.headRefOid + " " + .baseRefName')
  git -C "$REPO" fetch -q origin "$base" "pull/$pr/head"
  base_sha=$(git -C "$REPO" rev-parse "origin/$base")
  report=$BENCH_HOME/reports/pr$pr-${head:0:12}.md
  echo "== PR $pr: ${head:0:12} against $base (${base_sha:0:12})"
  local skip_re runtime
  skip_re=$(IFS='|'; echo "${SKIP[*]}")
  runtime=$(git -C "$REPO" diff --name-only "$base_sha...$head" | grep -Ev "$skip_re" || true)
  if ! $force && [ -z "$runtime" ]; then
    {
      echo "## Benchmark: PR $pr (\`${head:0:12}\`): not flown"
      echo
      echo "It changes nothing the vehicle runs (documentation, tests, the benchmark or its"
      echo "worlds): \`bench_pr.sh $pr --force\` flies it anyway."
    } > "$report"
    cat "$report"
    if $post; then (cd "$REPO" && gh pr comment "$pr" --body-file "$report"); fi
    return 0
  fi
  out_b=$("$HERE/bench_ref.sh" "$base_sha" | tail -1)
  out_c=$("$HERE/bench_ref.sh" "$head" | tail -1)
  status=0
  {
    echo "## Benchmark: PR $pr (\`${head:0:12}\`) against $base (\`${base_sha:0:12}\`)"
    echo
    echo "Suite: \`uav_nav_bringup/sim/bench/suite.txt\`; thresholds: \`gate.yaml\`."
    echo
    echo '```'
    python3 "$HERE/compare.py" "$out_b" "$out_c" || status=$?
    echo '```'
  } > "$report"
  cat "$report"
  if $post; then (cd "$REPO" && gh pr comment "$pr" --body-file "$report"); fi
  return "$status"
}

if [ "${args[0]}" = --open ]; then
  fails=0
  for pr in $(cd "$REPO" && gh pr list --state open --json number -q '.[].number'); do
    head=$(cd "$REPO" && gh pr view "$pr" --json headRefOid -q .headRefOid)
    [ -f "$BENCH_HOME/reports/pr$pr-${head:0:12}.md" ] && continue
    bench_one "$pr" || fails=$((fails + 1))
  done
  exit $((fails > 0))
fi
bench_one "${args[0]}"
