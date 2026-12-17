#!/usr/bin/env bash
# Make the adjudicated human consensus (annotators A and B) the ground truth, then regenerate
# the notebook, its tables and figures, scientific_report.md and the PDF report.
# Run it only after the yellow column final_decision of DeoNav-Data/human_annotations/adjudication/adjudication.xlsx is filled.
set -euo pipefail
BENCH="$(cd "$(dirname "$0")/.." && pwd)"
PY="${PY:-python3}"   # use the project virtual environment (see the README); override for tests
DATA="$BENCH/../../DeoNav-Data"
RES="$DATA/results/benchmark_2d"
cd "$BENCH"

# 1. human consensus -> results/gold_review.csv (column human_decision); originals stay in DeoNav-Data/human_annotations/backup_before_human_gold/
"$PY" annotation/analyze_annotations.py --independent B --apply \
  --note-b "Annotator B, who did not see the arbiter's decisions, annotator A's labels or the candidate answers." \
  | tee "$DATA/human_annotations/adjudication/apply.log"

# 2. recompute all_results.csv only if a human label differs from the arbiter (metrics.py itself is unchanged)
if grep -q "metrics.py --all" "$DATA/human_annotations/adjudication/apply.log"; then
  "$PY" metrics.py --all
fi

# 3. notebook (tables 1-16, figures, scientific_report.md) and PDF report
cd "$RES"
"$PY" "$BENCH"/report_tools/build_notebook.py notebook-analysis-completed.ipynb
"$PY" "$BENCH"/report_tools/run_notebook.py notebook-analysis-completed.ipynb
DEONAV_RES="$RES" "$PY" "$BENCH"/report_tools/build_report.py
