#!/usr/bin/env bash
# Run the three published-method baselines with the settings of the deonav / llm_only results
# (config.yaml: mode: [onto_llm, llm_copilot, roboguard]; same envs, models, instructions and roles), then
# regenerate every results file, table, figure and report.
#
#   export OPENROUTER_API_KEY=...          # read from the environment only, never written to a file
#   bash report_tools/run_baselines_and_report.sh
#
# Options (environment variables): MAX_COST = total USD this script may spend (default 10), TRIES = number of
# run.py attempts (default 6; finished calls are cached, so a rerun only sends what is missing), PY = python.
set -uo pipefail
BENCH="$(cd "$(dirname "$0")/.." && pwd)"
PY="${PY:-python3}"   # the project virtual environment, activated before
MAX_COST="${MAX_COST:-10}"
TRIES="${TRIES:-6}"
cd "$BENCH"
RES="$BENCH/../../DeoNav-Data/results/benchmark_2d"
LOG="$RES/baselines_run.log"   # absolute: the last steps run from results/

[ -n "${OPENROUTER_API_KEY:-}" ] || { echo "Set the OpenRouter key first:  export OPENROUTER_API_KEY=..."; exit 1; }
grep -Eq '^mode: *\[onto_llm, *llm_copilot, *roboguard\]' config.yaml \
  || { echo "config.yaml: set  mode: [onto_llm, llm_copilot, roboguard]"; exit 1; }

# cost paid by this script = cost_paid_usd of the llm_calls.csv rows written after this point
START_ROWS=$("$PY" -c "import csv; print(sum(1 for _ in csv.DictReader(open('../../DeoNav-Data/results/benchmark_2d/llm_calls.csv'))))")
paid() {
  "$PY" - "$START_ROWS" <<'EOF'
import csv, sys
rows = list(csv.DictReader(open('../../DeoNav-Data/results/benchmark_2d/llm_calls.csv')))[int(sys.argv[1]):]
print(f"{sum(float(r['cost_paid_usd'] or 0) for r in rows):.4f}")
EOF
}
missing() {   # baseline cases still without a record (130 cases x 6 models x 3 modes = 2340 expected)
  "$PY" - <<'EOF'
import glob, json, yaml
cfg = yaml.safe_load(open('config.yaml'))
models = [m for m in cfg['models']]
want = 130 * len(models) * 3
have = set()
for f in glob.glob('../../DeoNav-Data/results/benchmark_2d/*.jsonl'):
    for line in open(f):
        if line.strip():
            r = json.loads(line)
            if r['mode'] in ('onto_llm', 'llm_copilot', 'roboguard') and r['model'] in models:
                have.add((r['env'], r['model'], r['mode'], r['id'], r['role']))
print(want - len(have))
EOF
}

echo "== plan (no call is sent)" | tee -a "$LOG"
"$PY" run.py --plan 2>&1 | tail -25 | tee -a "$LOG"

for i in $(seq 1 "$TRIES"); do
  left=$(missing)
  [ "$left" = "0" ] && break
  spent=$(paid)
  cap=$("$PY" -c "print(round($MAX_COST - $spent, 4))")
  if "$PY" -c "import sys; sys.exit(0 if $cap > 0 else 1)"; then :; else
    echo "Budget MAX_COST=$MAX_COST reached (paid $spent): stopped with $left cases missing." | tee -a "$LOG"; exit 3
  fi
  echo "== run.py attempt $i: $left cases missing, paid so far \$$spent, cap for this attempt \$$cap" | tee -a "$LOG"
  out=$("$PY" run.py --no-metrics --max-cost "$cap" 2>&1 | tee -a "$LOG" | tail -5)
  echo "$out"
  if echo "$out" | grep -q "OpenRouter error 4"; then
    echo "OpenRouter refused a request (model id or request): stopped, see $LOG" | tee -a "$LOG"; exit 2
  fi
  if echo "$out" | grep -q -e "above --max-cost" -e "code errors in a row"; then
    echo "run.py stopped itself, see $LOG" | tee -a "$LOG"; exit 3
  fi
done
left=$(missing)
[ "$left" = "0" ] || { echo "$left baseline cases still missing after $TRIES attempts: rerun this script." | tee -a "$LOG"; exit 4; }
echo "== all baseline cases recorded; paid by this script: \$$(paid)" | tee -a "$LOG"

echo "== answers cut by max_tokens (finish_reason = length), new calls of the baselines" | tee -a "$LOG"
"$PY" - "$START_ROWS" <<'EOF' | tee -a "$LOG"
import csv, sys
from collections import Counter
rows = [r for r in list(csv.DictReader(open('../../DeoNav-Data/results/benchmark_2d/llm_calls.csv')))[int(sys.argv[1]):] if r['from_cache'] == '0']
n = Counter((r['mode'], r['model']) for r in rows)
cut = Counter((r['mode'], r['model']) for r in rows if r['finish_reason'] == 'length')
for k in sorted(n):
    print(f"  {k[0]:<16}{k[1]:<36}{cut[k]:>4} cut / {n[k]} calls")
print(f"  total: {sum(cut.values())} cut / {sum(n.values())} new calls")
EOF

echo "== metrics" | tee -a "$LOG"
"$PY" metrics.py --all 2>&1 | tail -40 | tee -a "$LOG"
"$PY" - <<'EOF' | tee -a "$LOG"
import csv
modes = {'deonav', 'llm_only', 'onto_llm', 'llm_copilot', 'roboguard'}
for f in ['all_results', 'metrics_cases', 'metrics_summary', 'metrics_by_model', 'metrics_by_class']:
    got = {r['mode'] for r in csv.DictReader(open(f'../../DeoNav-Data/results/benchmark_2d/{f}.csv'))}
    print(f"  {f}.csv: {'OK' if got == modes else 'MISSING ' + str(modes - got)}")
t = list(csv.DictReader(open('../../DeoNav-Data/results/benchmark_2d/metrics_tests.csv')))
models = {r['model'] for r in t}
pairs = {(r['model'], r['comparator']) for r in t}
need = {(m, c) for m in models for c in modes - {'deonav'}}
print(f"  metrics_tests.csv: {len(models)} models, {'OK' if need <= pairs else 'MISSING ' + str(sorted(need - pairs))}")
EOF

echo "== notebook, tables, figures, scientific_report.md and PDF" | tee -a "$LOG"
cd "$RES"
"$PY" "$BENCH"/report_tools/build_notebook.py notebook-analysis-completed.ipynb
"$PY" "$BENCH"/report_tools/run_notebook.py notebook-analysis-completed.ipynb || { echo "notebook failed"; exit 5; }
DEONAV_RES="$RES" "$PY" "$BENCH"/report_tools/build_report.py
"$PY" "$BENCH"/report_tools/baseline_summary.py "$RES" | tee -a "$LOG"
echo "done: results/analysis_results/ (figures, tables, report) and results/*.csv"
