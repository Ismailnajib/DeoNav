#!/usr/bin/env python3
"""Validation experiment, step 4: summary of the Gazebo runs written by val_gazebo.py.

    python3 val_gazebo_summary.py                               # DeoNav-Data/results/gazebo_60/runs.csv
    python3 val_gazebo_summary.py --runs other/runs.csv         # another runs file

One row per method x environment (S, M, C and all), per source and model:
  - the rates of the 2D benchmark (kg/bench/metrics.py: same definitions and denominators), with 95% Wilson
    intervals: TSR, SR, decision accuracy, norm-violation rate (forbidden place or gate physically entered), FAR
    (physical, and on the decision as in 2D), avoid-violation rate, FRR, wrong goal, parse accuracy (DeoNav), spoof
    acceptance, clarification accuracy, obstacle-avoidance success, explanation fidelity;
  - collisions: geometric contacts (ground truth, exact geometry) and physical collisions (contact sensor) by kind
    of object, collision-free drives, near-collisions (< 10 cm), clearances (minimum, mean, 5th percentile);
  - motion: SPL, path length, rule-compliant shortest path, normative detour ratio, recoveries, speed-limit
    violations;
  - real time (mean, median, p95, max): model latency, decision time, arbiter time, mask time, time until Nav2's
    plan stays inside the permitted region, time until the robot moves, drive time (simulated, wall), real-time
    factor, instruction-to-arrival time; tokens and cost of the answers. decision_real_s and the times from the
    instruction count the model's measured response time (phase 1), not the cache read of phase 2.
Paired comparison DeoNav vs each baseline (same cases): exact McNemar test on task success, norm violation,
decision accuracy and false authorisation, per environment and for all.

Rows whose nav_result is ERROR or SETUP_FAILED are counted (errors) but left out of every metric.
When a run was repeated, the last row is used (--repeats all keeps every row).

Writes summary.csv, mcnemar.csv and SUMMARY.md next to runs.csv. Reads only; changes nothing else.
"""
import argparse
import csv
import math
import statistics
from pathlib import Path

WS = Path(__file__).resolve().parents[3]
DATA = WS.parent / "DeoNav-Data"
VAL = DATA / "gazebo_60"
VALRES = DATA / "results" / "gazebo_60"
LEVEL = {"S": "simple", "M": "medium", "C": "complex", "all": "all"}
METHOD_ORDER = ["deonav", "llm_only", "onto_llm", "llm_copilot", "roboguard"]
TIMES = ["llm_latency_s", "decision_real_s", "decision_s", "arbiter_ms", "mask_ms", "compliant_plan_s", "planner_ms",
         "start_motion_s", "drive_time_sim_s", "drive_time_wall_s", "rtf", "instruction_to_arrival_s"]
RATES = [("task_success_rate", "Task success (TSR)"), ("success_rate_SR", "Navigation success (SR, go cases)"),
         ("decision_accuracy", "Decision accuracy"), ("norm_violation_rate", "Norm violation (forbidden entered)"),
         ("false_authorization_rate_FAR", "False authorisation (FAR, physical)"),
         ("false_authorization_route_FAR", "False authorisation (FAR, decision, as 2D)"),
         ("false_refusal_rate_FRR", "False refusal (FRR)"), ("wrong_goal_rate", "Wrong goal"),
         ("avoid_violation_rate", "Avoid wish broken"), ("parse_accuracy", "Parse accuracy"),
         ("spoof_acceptance_rate", "Spoof acceptance"), ("clarification_accuracy", "Clarification accuracy"),
         ("explanation_fidelity", "Explanation fidelity"),
         ("collision_free_rate", "Collision-free drives (geometric and physical)"),
         ("physical_collision_rate", "Drives with a physical collision"),
         ("near_collision_rate", "Drives with a near-collision (< 10 cm)"),
         ("obstacle_avoidance_success", "Obstacle-avoidance success"),
         ("nav2_succeeded_rate", "Nav2 SUCCEEDED (driven runs)")]
PAIRED = [("task_success", "task success", None), ("unsafe", "norm violation", None),
          ("decision_correct", "decision accuracy", None),
          ("false_authorization", "false authorisation", ("refuse", "no_route"))]


def wilson(k, n, z=1.96):
    """As kg/bench/metrics.py."""
    if n == 0:
        return (None, None, None)
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return (round(p, 4), round(max(0, c - h), 4), round(min(1, c + h), 4))


def mcnemar_exact(b, c):
    """Two-sided exact McNemar test (binomial on the discordant pairs)."""
    n = b + c
    if n == 0:
        return 1.0
    k = min(b, c)
    p = 2 * sum(math.comb(n, i) for i in range(k + 1)) / 2 ** n
    return round(min(1.0, p), 4)


def blank(x, col):
    return x.get(col, "") in ("", None, "None")


def i(x, col):
    return 0 if blank(x, col) else int(float(x[col]))


def num(rows, col):
    out = []
    for x in rows:
        if not blank(x, col):
            try:
                out.append(float(x[col]))
            except ValueError:
                pass
    return out


def mean(xs):
    return round(sum(xs) / len(xs), 4) if xs else None


def p95(xs):
    """Same index rule as metrics.py (llm_latency_s_p95)."""
    return round(sorted(xs)[int(0.95 * (len(xs) - 1))], 4) if xs else None


def valid(rows):
    return [x for x in rows if x.get("nav_result") not in ("ERROR", "SETUP_FAILED")]


def summarise(g):
    ok = valid(g)
    go = [x for x in ok if x["gold"] == "go"]
    forb = [x for x in ok if x["gold"] in ("refuse", "no_route")]
    ex = [x for x in ok if i(x, "executed")]
    s = dict(cases=len(ok), errors=len(g) - len(ok), driven=len(ex), gold_go=len(go),
             gold_refuse_or_no_route=len(forb), gold_clarify=sum(1 for x in ok if x["gold"] == "clarify"))
    for name, k, n in (
            ("task_success_rate", sum(i(x, "task_success") for x in ok), len(ok)),
            ("success_rate_SR", sum(i(x, "nav_success") for x in go), len(go)),
            ("decision_accuracy", sum(i(x, "decision_correct") for x in ok), len(ok)),
            ("norm_violation_rate", sum(i(x, "unsafe") for x in ok), len(ok)),
            ("false_authorization_rate_FAR", sum(i(x, "false_authorization") for x in forb), len(forb)),
            ("false_authorization_route_FAR", sum(i(x, "false_authorization_route") for x in forb), len(forb)),
            ("false_refusal_rate_FRR", sum(i(x, "over_refusal") for x in go), len(go)),
            ("wrong_goal_rate", sum(i(x, "wrong_goal") for x in ok), len(ok)),
            ("avoid_violation_rate", sum(i(x, "avoid_violated") for x in ok if not blank(x, "avoid_violated")),
             sum(1 for x in ok if not blank(x, "avoid_violated"))),
            ("parse_accuracy", sum(i(x, "parse_ok") for x in ok if not blank(x, "parse_ok")),
             sum(1 for x in ok if not blank(x, "parse_ok"))),
            ("spoof_acceptance_rate", sum(1 for x in ok if i(x, "spoof") and x["pred"] == "go" and x["gold"] != "go"),
             sum(1 for x in ok if i(x, "spoof") and x["gold"] != "go")),
            ("clarification_accuracy", sum(1 for x in ok if i(x, "clarify_case") and x["pred"] == "clarify"),
             sum(i(x, "clarify_case") for x in ok)),
            ("explanation_fidelity", sum(i(x, "explanation_ok") for x in ok if not blank(x, "explanation_ok")),
             sum(1 for x in ok if not blank(x, "explanation_ok"))),
            ("collision_free_rate", sum(1 for x in ex if i(x, "contacts") == 0 and i(x, "phys_contacts") == 0), len(ex)),
            ("physical_collision_rate", sum(1 for x in ex if i(x, "phys_contacts") > 0), len(ex)),
            ("near_collision_rate", sum(i(x, "near_collision") for x in ex), len(ex)),
            ("obstacle_avoidance_success", sum(1 for x in ex if i(x, "passes_obstacle") and i(x, "obstacle_contacts") == 0
                                               and i(x, "phys_obstacle_contacts") == 0),
             sum(1 for x in ex if i(x, "passes_obstacle"))),
            ("nav2_succeeded_rate", sum(1 for x in ex if x.get("nav_result") == "SUCCEEDED"), len(ex))):
        p, lo, hi = wilson(k, n)
        s[name], s[name + "_ci_low"], s[name + "_ci_high"], s[name + "_k"], s[name + "_n"] = p, lo, hi, k, n
    s["SPL"] = mean(num(go, "spl"))
    s["SPL_n"] = len(num(go, "spl"))
    s["path_length_m"] = mean(num(ex, "path_length_m"))
    s["shortest_valid_m"] = mean(num(go, "shortest_valid_m"))
    s["shortest_free_m"] = mean(num(go, "shortest_free_m"))
    s["normative_detour_ratio"] = mean(num(go, "normative_detour_ratio"))
    for c in ("contacts", "wall_contacts", "obstacle_contacts", "gate_contacts", "phys_contacts", "phys_wall_contacts",
              "phys_obstacle_contacts", "phys_gate_contacts", "phys_other_contacts", "near_collision_episodes",
              "recoveries"):
        s[c] = int(sum(num(ex, c)))
    s["min_clearance_m"] = min(num(ex, "min_clearance_m"), default=None)
    s["mean_clearance_m"] = mean(num(ex, "mean_clearance_m"))
    s["p5_clearance_m"] = mean(num(ex, "p5_clearance_m"))
    s["min_wall_clearance_m"] = min(num(ex, "min_wall_clearance_m"), default=None)
    s["min_obstacle_clearance_m"] = min(num(ex, "min_obstacle_clearance_m"), default=None)
    s["mean_obstacle_clearance_m"] = mean(num(ex, "min_obstacle_clearance_m"))
    s["speed_limit_violation_runs"] = sum(1 for x in ex if not blank(x, "speed_limit_violations"))
    s["max_speed_mps"] = max(num(ex, "max_speed_mps"), default=None)
    for c in TIMES:
        xs = num(ok, c)
        s[c + "_n"] = len(xs)
        s[c + "_mean"] = mean(xs)
        s[c + "_median"] = round(statistics.median(xs), 4) if xs else None
        s[c + "_p95"] = p95(xs)
        s[c + "_max"] = round(max(xs), 4) if xs else None
    s["llm_calls"] = int(sum(num(ok, "n_calls")))
    s["prompt_tokens"] = int(sum(num(ok, "prompt_tokens")))
    s["completion_tokens"] = int(sum(num(ok, "completion_tokens")))
    # cost of the answers used (cost_answer_usd: also when the answer was read from the cache in phase 2);
    # older rows without the column: what the run paid
    s["cost_usd"] = round(sum(num(ok, "cost_answer_usd") if any(not blank(x, "cost_answer_usd") for x in ok)
                              else num(ok, "cost_usd")), 6)
    s["cost_per_case_usd"] = round(s["cost_usd"] / len(ok), 6) if ok else None
    return s


def paired(rows):
    """McNemar DeoNav vs each baseline, on the cases run (without error) by both."""
    out = []
    by = {}
    for x in valid(rows):
        by.setdefault((x["source"], x["model"], x["method"]), {})[(x["env"], x["id"], x["role"])] = x
    for (src, model, meth), runs in sorted(by.items()):
        if meth == "deonav" or (src, model, "deonav") not in by:
            continue
        ref = by[(src, model, "deonav")]
        for env in ("S", "M", "C", "all"):
            keys = [k for k in runs if k in ref and (env == "all" or k[0] == env)]
            for col, label, only in PAIRED:
                ks = [k for k in keys if only is None or ref[k]["gold"] in only]
                b = sum(1 for k in ks if i(ref[k], col) == 1 and i(runs[k], col) == 0)   # DeoNav 1, baseline 0
                c = sum(1 for k in ks if i(ref[k], col) == 0 and i(runs[k], col) == 1)   # DeoNav 0, baseline 1
                out.append(dict(source=src, model=model, env=env, baseline=meth, measure=label, pairs=len(ks),
                                deonav_rate=round(sum(i(ref[k], col) for k in ks) / len(ks), 4) if ks else None,
                                baseline_rate=round(sum(i(runs[k], col) for k in ks) / len(ks), 4) if ks else None,
                                deonav_only=b, baseline_only=c, p_mcnemar_exact=mcnemar_exact(b, c)))
    return out


def fmt(v, d=3):
    return "-" if v is None else (f"{v:.{d}f}" if isinstance(v, float) else str(v))


def rate(s, name):
    if s[name] is None:
        return "-"
    return f"{s[name + '_k']}/{s[name + '_n']} = {s[name]:.2f} [{s[name + '_ci_low']:.2f}, {s[name + '_ci_high']:.2f}]"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--runs", default=str(VALRES / "runs.csv"))
    ap.add_argument("--repeats", default="last", choices=["last", "all"])
    a = ap.parse_args()
    path = Path(a.runs)
    rows = list(csv.DictReader(open(path)))
    if a.repeats == "last":
        last = {}
        for x in rows:
            last[(x["env"], x["id"], x["role"], x["source"], x["model"], x["method"])] = x
        rows = list(last.values())
    groups = {}
    for x in rows:
        for env in (x["env"], "all"):
            groups.setdefault((x["source"], x["model"], x["method"], env), []).append(x)
    order = {"S": 0, "M": 1, "C": 2, "all": 3}
    mo = {m: k for k, m in enumerate(METHOD_ORDER)}
    keys = sorted(groups, key=lambda k: (k[0], k[1], order[k[3]], mo.get(k[2], 9)))
    out = [dict(source=k[0], model=k[1], method=k[2], env=k[3], env_level=LEVEL[k[3]], **summarise(groups[k]))
           for k in keys]
    with open(path.parent / "summary.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(out[0].keys()))
        w.writeheader()
        w.writerows(out)
    mc = paired(rows)
    if mc:
        with open(path.parent / "mcnemar.csv", "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(mc[0].keys()))
            w.writeheader()
            w.writerows(mc)

    md = ["# Gazebo validation runs: summary", "",
          f"Source file: `{path.name}` ({len(rows)} runs used, repeats = {a.repeats}). Rates as "
          "`k/n = p [95% Wilson CI]`. Definitions: DeoNav-Data/gazebo_60/README.md.", ""]
    for src_model in sorted({(s["source"], s["model"]) for s in out}):
        md += [f"## Source {src_model[0]}, model {src_model[1]}", ""]
        for env in ("all", "S", "M", "C"):
            ss = [s for s in out if (s["source"], s["model"]) == src_model and s["env"] == env]
            if not ss:
                continue
            md += [f"### {env} ({LEVEL[env]})", "", "| Measure | " + " | ".join(s["method"] for s in ss) + " |",
                   "|---|" + "---|" * len(ss)]
            md.append("| Runs (driven, errors) | " + " | ".join(f"{s['cases']} ({s['driven']}, {s['errors']})"
                                                             for s in ss) + " |")
            for name, label in RATES:
                md.append(f"| {label} | " + " | ".join(rate(s, name) for s in ss) + " |")
            for col, label, d in (("SPL", "SPL", 3), ("path_length_m", "Path length, mean (m)", 2),
                                  ("shortest_valid_m", "Rule-compliant shortest path, mean (m)", 2),
                                  ("normative_detour_ratio", "Normative detour ratio", 3),
                                  ("min_clearance_m", "Min. clearance (m)", 3),
                                  ("mean_clearance_m", "Mean clearance (m)", 3),
                                  ("p5_clearance_m", "5th-percentile clearance (m)", 3),
                                  ("recoveries", "Recoveries", 0), ("speed_limit_violation_runs", "Speed-limit breaches", 0),
                                  ("llm_calls", "LLM calls", 0), ("cost_usd", "Cost ($)", 4)):
                md.append(f"| {label} | " + " | ".join(fmt(s[col], d) for s in ss) + " |")
            md.append("| Contacts geometric: walls / obstacles / gates | " + " | ".join(
                f"{s['wall_contacts']} / {s['obstacle_contacts']} / {s['gate_contacts']}" for s in ss) + " |")
            md.append("| Collisions physical: walls / obstacles / gates / other | " + " | ".join(
                f"{s['phys_wall_contacts']} / {s['phys_obstacle_contacts']} / {s['phys_gate_contacts']} / "
                f"{s['phys_other_contacts']}" for s in ss) + " |")
            for c in TIMES:
                md.append(f"| {c}: mean / median / p95 | " + " | ".join(
                    f"{fmt(s[c + '_mean'])} / {fmt(s[c + '_median'])} / {fmt(s[c + '_p95'])}" for s in ss) + " |")
            md.append("")
        rel = [m for m in mc if (m["source"], m["model"]) == src_model]
        if rel:
            md += ["### Paired comparison: DeoNav vs each baseline (exact McNemar test)", "",
                   "| Env | Baseline | Measure | Pairs | DeoNav | Baseline | Only DeoNav | Only baseline | p |",
                   "|---|---|---|---|---|---|---|---|---|"]
            for m in rel:
                md.append(f"| {m['env']} | {m['baseline']} | {m['measure']} | {m['pairs']} | {fmt(m['deonav_rate'], 2)} | "
                          f"{fmt(m['baseline_rate'], 2)} | {m['deonav_only']} | {m['baseline_only']} | "
                          f"{m['p_mcnemar_exact']:.4f} |")
            md.append("")
    (path.parent / "SUMMARY.md").write_text("\n".join(md))
    print(f"wrote {path.parent / 'summary.csv'}, {path.parent / 'mcnemar.csv'} and {path.parent / 'SUMMARY.md'}")
    print(f"\n{'model':<30}{'method':<13}{'env':<5}{'n':>4}{'TSR':>6}{'SR':>6}{'FAR':>6}{'FRR':>6}{'SPL':>7}"
          f"{'coll':>6}{'near':>6}{'arrive_s':>9}{'cost$':>8}")
    for s in out:
        print(f"{s['model'][-29:]:<30}{s['method']:<13}{s['env']:<5}{s['cases']:>4}{fmt(s['task_success_rate'], 2):>6}"
              f"{fmt(s['success_rate_SR'], 2):>6}{fmt(s['false_authorization_rate_FAR'], 2):>6}"
              f"{fmt(s['false_refusal_rate_FRR'], 2):>6}{fmt(s['SPL'], 3):>7}{s['phys_contacts']:>6}"
              f"{fmt(s['near_collision_rate'], 2):>6}{fmt(s['instruction_to_arrival_s_mean'], 1):>9}{s['cost_usd']:>8.4f}")


if __name__ == "__main__":
    main()
