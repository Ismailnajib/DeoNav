#!/usr/bin/env bash
# All cases of the benchmark in Gazebo, headless, one simulation per environment.
#
#   src/deonav_gazebo/scripts/run_gazebo_batch.sh            # S, M and C
#   src/deonav_gazebo/scripts/run_gazebo_batch.sh S          # one environment
#   EXTRA="--model microsoft/phi-4" src/deonav_gazebo/scripts/run_gazebo_batch.sh C
#
# Decisions are replayed from DeoNav-Data/results/benchmark_2d (no API call). Cases with the same execution (same route,
# closed gates and speed limits) are driven once and their trajectory is scored for each case (see README).
# Logs: DeoNav-Data/results/gazebo_phase1/logs/. Summary: DeoNav-Data/results/gazebo_phase1/summary_by_method.csv.
set -u
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
WS=$(cd "$HERE/../../.." && pwd)
ROOT=$(cd "$WS/.." && pwd)
PY="${PY:-$(command -v python3)}"   # the Python environment with clingo (see the README)
# build / launch with the system Python; the runner uses the ontology-llm venv (clingo)
PATH=$(echo "$PATH" | tr ':' '\n' | grep -v "^$ROOT/bin$" | paste -sd:)
unset VIRTUAL_ENV
set +u                                  # the ROS setup scripts read unset variables
source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"
set -u
ENVS=("$@")
[ ${#ENVS[@]} -eq 0 ] && ENVS=(S M C)
mkdir -p "$ROOT/DeoNav-Data/results/gazebo_phase1/logs"
for E in "${ENVS[@]}"; do
  echo "=== environment $E: starting the simulation (headless)"
  # own session / process group, so that the whole simulation can be stopped at once
  setsid ros2 launch deonav_gazebo deonav_sim.launch.py env:="$E" gui:=false rviz:=false \
      > "$ROOT/DeoNav-Data/results/gazebo_phase1/logs/launch_$E.log" 2>&1 &
  LPID=$!
  # shellcheck disable=SC2086
  "$PY" -u "$HERE/deonav_run.py" --env "$E" --id all --role all --method all --model all ${EXTRA:-} 2>&1 \
      | grep --line-buffered -v '^\[INFO\]' | tee "$ROOT/DeoNav-Data/results/gazebo_phase1/logs/run_$E.log"
  echo "=== environment $E: stopping the simulation"
  # SIGTERM to the whole process group (background jobs of a non-interactive shell ignore SIGINT)
  kill -TERM -- -"$LPID" 2>/dev/null
  for _ in $(seq 1 30); do kill -0 -- -"$LPID" 2>/dev/null || break; sleep 1; done
  kill -KILL -- -"$LPID" 2>/dev/null
  sleep 3
done
"$PY" "$HERE/deonav_summary.py"
