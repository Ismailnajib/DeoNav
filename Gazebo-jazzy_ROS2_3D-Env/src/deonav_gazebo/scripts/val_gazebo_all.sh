#!/bin/bash
# Validation experiment in Gazebo: 60 instructions (S, M, C) x DeoNav and the 4 baselines x the 6 planner models.
#
#   read -rsp "OpenRouter key: " OPENROUTER_API_KEY; echo; export OPENROUTER_API_KEY   # this terminal only
#   ./val_gazebo_all.sh --allow-paid              # phase 1 (paid decisions), then phase 2 (drives S, M, C)
#   ./val_gazebo_all.sh --allow-paid --background # the same, detached: goes on after the terminal is closed
#                                                 # (output: <out>/logs/console_<time>.log; stop: kill -INT -- -<pid>)
#   ./val_gazebo_all.sh --allow-paid --no-drive   # phase 1 only
#   ./val_gazebo_all.sh --drive                   # phase 2 only, all environments (no key, no cost)
#   ./val_gazebo_all.sh --drive C                 # phase 2, one environment (resume: runs done are skipped)
#   ./val_gazebo_all.sh --test /tmp/x S --cases VS13,VS02   # runner test: mock answers, no API call,
#                                                            # written outside the project, not a result
# Options: --models all (default, the 6 models of the 2D benchmark, cheapest first) or a comma list;
#          --methods deonav,llm_only,... (default all five); --cases VS13,VC19; --budget 5.50; --redo.
#
# Phase 1, decisions (no simulation): every model decides every instruction with every method. All the paid
# OpenRouter calls are made here, cheapest model first, and saved (DeoNav-Data/cached_answers/gazebo_60); one row per
# decision in decisions.csv. The runner stops before a call once the experiment has paid --budget dollars; the
# same command resumes (saved answers are not paid again).
# Phase 2, drives: for each environment, starts the simulation headless (plain world, as the earlier Gazebo runs),
# waits until Nav2 is active (relaunched up to 3 times if the bring-up fails), drives every decision with the saved
# answers, stops the whole simulation, then the next environment. The key is removed from phase 2 and the runner
# cannot send a request. Runs already in runs.csv are skipped, so the same command resumes a stopped run.
# Simulation and runner use their own Gazebo partition and ROS domain. At the end: val_gazebo_summary.py.
# Logs in <out>/logs/: run_info, decide, launch_<env>, run_<env>, summary.

SCRIPTS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$(cd "$SCRIPTS/../../.." && pwd)"
PY="${PY:-$(command -v python3)}"           # Python environment with clingo, networkx, shapely (see the README)
DOMAIN="${DEONAV_VAL_DOMAIN:-57}"                 # ROS domain of the simulation and the runner
NAV2_WAIT=180                                     # s: longest wait for Nav2 after the launch
LAUNCH_TRIES=3                                    # Nav2 bring-up can fail at random (a lost lifecycle service
                                                  # reply leaves AMCL unconfigured): then the launch is restarted

usage() { sed -n '2,14p' "$0" | sed 's/^# \{0,1\}//'; exit 2; }

ORIG=()
for x in "$@"; do [ "$x" = --background ] || ORIG+=("$x"); done
MODE="" OUT="" CASES="" ENVS=() PASS=() MODELS="all" DECIDE=1 DRIVE=1 BUDGET=() BG=0
while [ $# -gt 0 ]; do
  case "$1" in
    --allow-paid) MODE=live; shift ;;
    --background) BG=1; shift ;;
    --drive) MODE=live; DECIDE=0; shift ;;
    --no-drive) DRIVE=0; shift ;;
    --test) MODE=test; OUT="$2"; shift 2 ;;
    --cases) CASES="$2"; shift 2 ;;
    --models) MODELS="$2"; shift 2 ;;
    --methods) PASS+=("$1" "$2"); shift 2 ;;
    --budget) BUDGET=(--budget "$2"); shift 2 ;;
    --redo) PASS+=("$1"); shift ;;
    S|M|C) ENVS+=("$1"); shift ;;
    -h|--help) usage ;;
    *) echo "unknown argument: $1"; usage ;;
  esac
done
[ -n "$MODE" ] || { echo "give --allow-paid (the experiment), --drive (phase 2 only) or --test DIR (runner test)"; usage; }
[ $DECIDE -eq 1 ] || [ $DRIVE -eq 1 ] || { echo "--drive and --no-drive together: nothing to do"; exit 2; }
[ ${#ENVS[@]} -gt 0 ] || ENVS=(S M C)
OPTS=("${PASS[@]}")
PASS+=(--models "$MODELS")

if [ "$MODE" = live ]; then
  OUT="$WS/../DeoNav-Data/results/gazebo_60"
  if [ $DECIDE -eq 1 ]; then
    [ -n "$OPENROUTER_API_KEY" ] || { echo "OPENROUTER_API_KEY is not set in this terminal: nothing started"; exit 1; }
  fi
  SRC=(--source live)
else
  [ -n "$OUT" ] || usage
  mkdir -p "$OUT" && OUT="$(cd "$OUT" && pwd)"
  REPO="$(cd "$WS/.." && pwd)"; case "$OUT/" in "$REPO"/*) echo "--test writes outside the project (test runs are not results): $OUT"; exit 1 ;; esac
  SRC=(--source test)
fi
[ -x "$PY" ] || { echo "python not found: $PY"; exit 1; }
[ -f "$WS/install/setup.bash" ] || { echo "build the workspace first (colcon build --packages-select deonav_gazebo)"; exit 1; }
if [ $DRIVE -eq 1 ] && command -v nvidia-smi >/dev/null && nvidia-smi 2>&1 | grep -q "version mismatch"; then
  echo "NVIDIA driver/library version mismatch: the driver was updated and the computer not restarted yet, so"
  echo "Gazebo cannot start. Restart the computer first (or run phase 1 only with --no-drive). Nothing started."
  exit 1
fi

if [ $BG -eq 1 ]; then
  # Detached: own session, no terminal; the key (if any) stays only in the environment of this process.
  mkdir -p "$OUT/logs"
  CL="$OUT/logs/console_$(date +%Y%m%d_%H%M%S).log"
  setsid nohup "$SCRIPTS/$(basename "$0")" "${ORIG[@]}" > "$CL" 2>&1 < /dev/null &
  echo "started in the background, pid $! (this terminal can be closed)"
  echo "  follow:  tail -f $CL"
  echo "  stop:    kill -INT -- -$!"
  exit 0
fi

TS="$(date +%Y%m%d_%H%M%S)"
LOGS="$OUT/logs"
mkdir -p "$LOGS"
GZP="deonav_val_${TS}_$$"
{
  echo "date: $(date '+%Y-%m-%d %H:%M:%S')"
  echo "mode: $MODE ($([ "$MODE" = live ] && echo 'live OpenRouter answers' || echo 'mock answers, no API call'))"
  echo "phases: $([ $DECIDE -eq 1 ] && echo '1 (decisions) ')$([ $DRIVE -eq 1 ] && echo '2 (drives)')"
  echo "models: $MODELS; other options: ${OPTS[*]} ${BUDGET[*]}"
  echo "environments: ${ENVS[*]}"
  echo "cases: ${CASES:-all 20 of each environment}"
  echo "results: $OUT"
  echo "world: plain (labels:=false), headless; robot: rover"
  echo "gazebo partition: $GZP; ROS domain: $DOMAIN"
  echo "gz sim: $(source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; gz sim --versions 2>/dev/null | head -1); ROS 2: jazzy"
} > "$LOGS/run_info_$TS.txt"
cat "$LOGS/run_info_$TS.txt"

LP=""
stop_sim() {
  # The launch runs in its own session (setsid): its id is $LP. gz sim starts the server in another process group
  # of the same session, so everything left in the session is killed at the end.
  [ -n "$LP" ] || return 0
  kill -INT -- -"$LP" 2>/dev/null
  for i in $(seq 1 30); do
    [ "$(ps -eo sid= | awk -v p="$LP" '$1==p' | wc -l)" -eq 0 ] && break
    sleep 1
  done
  ps -eo pid=,sid= | awk -v p="$LP" '$2==p {print $1}' | xargs -r kill -KILL 2>/dev/null
  LP=""
}
trap 'echo; echo "interrupted: stopping the simulation"; stop_sim; exit 130' INT TERM
trap 'stop_sim' EXIT

STATUS=0
ENV_LIST="$(IFS=,; echo "${ENVS[*]}")"

# ------------------------------------------------------------------ phase 1: decisions (all paid calls)
if [ $DECIDE -eq 1 ]; then
  echo
  echo "== phase 1: decisions ($(date +%H:%M:%S))"
  if [ "$MODE" = live ]; then KEYENV=(); PAID=(--allow-paid); else KEYENV=(env -u OPENROUTER_API_KEY); PAID=(); fi
  (
    source /opt/ros/jazzy/setup.bash && source "$WS/install/setup.bash" && cd "$SCRIPTS" || exit 1
    export PYTHONDONTWRITEBYTECODE=1
    exec "${KEYENV[@]}" "$PY" -u val_gazebo.py --decide-only --env "$ENV_LIST" "${SRC[@]}" "${PAID[@]}" \
      --out "$OUT" ${CASES:+--cases "$CASES"} "${BUDGET[@]}" "${PASS[@]}"
  ) 2>&1 | tee "$LOGS/decide_$TS.log"
  rc=${PIPESTATUS[0]}
  echo "== phase 1: done, exit code $rc ($(date +%H:%M:%S))"
  if [ "$rc" -ne 0 ]; then
    echo "== phase 1 stopped (budget stop or error, see $LOGS/decide_$TS.log): no drive started."
    echo "   After adding credit: the same command with --budget <new limit> resumes (saved answers are not paid again)."
    echo "   To drive only what was decided: ./val_gazebo_all.sh --drive"
    exit "$rc"
  fi
fi

# ------------------------------------------------------------------ phase 2: drives (saved answers, no call)
if [ $DRIVE -eq 1 ]; then
  for E in "${ENVS[@]}"; do
    EC=""
    if [ -n "$CASES" ]; then
      EC="$(echo "$CASES" | tr ',' '\n' | grep "^V$E" | paste -sd, -)"
      [ -n "$EC" ] || { echo "== $E: no case given for this environment, skipped"; continue; }
    fi
    RL="$LOGS/run_${E}_$TS.log"
    if command -v nvidia-smi >/dev/null && nvidia-smi 2>&1 | grep -q "version mismatch"; then
      # an automatic driver update replaced the NVIDIA libraries but the old kernel module is still loaded:
      # no new process can render, gz sim crashes at start. Only a restart of the computer fixes it.
      echo "== $E: NVIDIA driver/library version mismatch (driver updated, computer not restarted yet):"
      echo "   restart the computer, then resume with: ./val_gazebo_all.sh --drive (runs done are skipped)"
      STATUS=1
      break
    fi
    ready=0
    for try in $(seq 1 $LAUNCH_TRIES); do
      LL="$LOGS/launch_${E}_$TS.log"
      [ "$try" -gt 1 ] && LL="$LOGS/launch_${E}_${TS}_try$try.log"
      echo
      echo "== phase 2, $E: starting the simulation ($(date +%H:%M:%S)), try $try of $LAUNCH_TRIES"
      setsid env -i HOME="$HOME" USER="$USER" PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin \
          GZ_PARTITION="$GZP" ROS_DOMAIN_ID="$DOMAIN" \
          bash --noprofile --norc -c "source /opt/ros/jazzy/setup.bash && source '$WS/install/setup.bash' && \
            exec ros2 launch deonav_gazebo deonav_sim.launch.py env:=$E gui:=false rviz:=false labels:=false" \
          > "$LL" 2>&1 < /dev/null &
      LP=$!
      for i in $(seq 1 $((NAV2_WAIT * 2))); do
        grep -q "lifecycle_manager_navigation\].*Managed nodes are active" "$LL" && { ready=1; break; }
        grep -q "Aborting bringup" "$LL" && break
        grep -q "\[gz-1\]: process has died" "$LL" && break     # the simulator itself crashed
        kill -0 "$LP" 2>/dev/null || break
        sleep 0.5
      done
      [ $ready -eq 1 ] && break
      echo "== $E: Nav2 did not come up (see $LL): stopping this launch"
      stop_sim
      sleep 3
    done
    if [ $ready -ne 1 ]; then
      echo "== $E: Nav2 not active after $LAUNCH_TRIES launches: stopping"
      STATUS=1
      break
    fi
    echo "== $E: Nav2 active, driving the cases"
    (
      source /opt/ros/jazzy/setup.bash && source "$WS/install/setup.bash" && cd "$SCRIPTS" || exit 1
      export GZ_PARTITION="$GZP" ROS_DOMAIN_ID="$DOMAIN" PYTHONDONTWRITEBYTECODE=1
      exec env -u OPENROUTER_API_KEY "$PY" -u val_gazebo.py --env "$E" "${SRC[@]}" --cache-only --out "$OUT" \
        ${EC:+--cases "$EC"} "${PASS[@]}"
    ) 2>&1 | tee "$RL"
    rc=${PIPESTATUS[0]}
    stop_sim
    echo "== $E: done, runner exit code $rc ($(date +%H:%M:%S))"
    if [ "$rc" -ne 0 ]; then
      echo "== the runner stopped (error, see $RL): no further environment"
      STATUS=$rc
      break
    fi
  done
fi

if [ -f "$OUT/runs.csv" ]; then
  echo
  ( source /opt/ros/jazzy/setup.bash && PYTHONDONTWRITEBYTECODE=1 "$PY" "$SCRIPTS/val_gazebo_summary.py" --runs "$OUT/runs.csv" ) \
    2>&1 | tee "$LOGS/summary_$TS.log"
fi
exit $STATUS
