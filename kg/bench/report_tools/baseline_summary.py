"""Summary of a results folder for the report on the baseline run: real cost paid (cost_paid_usd of llm_calls.csv)
in total and by mode (RoboGuard's guard calls counted with RoboGuard), and one table model x mode with TSR, SR, SPL,
NVR, FAR, FRR, clarification accuracy and cost (from metrics_by_model.csv).

    python3 report_tools/baseline_summary.py [results folder]      (default: DeoNav-Data/results/benchmark_2d)
"""
import csv
import sys
from collections import defaultdict
from pathlib import Path

RES = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parents[3] / "DeoNav-Data" / "results" / "benchmark_2d"
ORDER = ["deonav", "llm_only", "onto_llm", "llm_copilot", "roboguard"]
LABEL = {"deonav": "DeoNav", "llm_only": "LLM-only", "onto_llm": "Onto-LLM-TAMP", "llm_copilot": "LLM Copilot",
         "roboguard": "RoboGuard"}

paid, calls, new = defaultdict(float), defaultdict(int), defaultdict(int)
cut = defaultdict(int)
for r in csv.DictReader(open(RES / "llm_calls.csv")):
    mode = r["mode"].replace("_guard", "")
    paid[mode] += float(r["cost_paid_usd"] or 0)
    calls[mode] += 1
    new[mode] += r["from_cache"] == "0"
    cut[mode] += r["finish_reason"] == "length"
print("Real cost paid (sum of cost_paid_usd in llm_calls.csv)")
print(f"  {'mode':<15}{'rows':>7}{'new calls':>11}{'cut (length)':>14}{'paid USD':>11}")
for m in [m for m in ORDER if m in paid] + sorted(set(paid) - set(ORDER)):
    print(f"  {LABEL.get(m, m):<15}{calls[m]:>7}{new[m]:>11}{cut[m]:>14}{paid[m]:>11.4f}")
print(f"  {'total':<15}{sum(calls.values()):>7}{sum(new.values()):>11}{sum(cut.values()):>14}{sum(paid.values()):>11.4f}")

rows = list(csv.DictReader(open(RES / "metrics_by_model.csv")))
f = lambda v: "-" if v in ("", None) else f"{float(v):.3f}"
print("\nModel x mode (metrics_by_model.csv)")
print("| model | mode | TSR | SR | SPL | NVR | FAR | FRR | clarification acc. | cost USD |")
print("|---|---|---|---|---|---|---|---|---|---|")
models = list(dict.fromkeys(r["model"] for r in rows))
for mdl in models:
    for m in ORDER:
        for r in rows:
            if r["model"] == mdl and r["mode"] == m:
                print(f"| {mdl} | {LABEL[m]} | {f(r['task_success_rate'])} | {f(r['success_rate_SR'])} | {f(r['SPL'])} | "
                      f"{f(r['norm_violation_rate'])} | {f(r['false_authorization_rate_FAR'])} | "
                      f"{f(r['false_refusal_rate_FRR'])} | {f(r['clarification_accuracy'])} | {float(r['cost_usd']):.4f} |")
