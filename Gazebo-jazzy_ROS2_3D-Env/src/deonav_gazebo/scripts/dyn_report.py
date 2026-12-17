#!/usr/bin/env python3
"""Summaries and plots of the dynamic Gazebo runs (no ROS).

    PY=python3          # the project virtual environment
    $PY dyn_report.py --tag pilot_C            # DeoNav-Data/results/gazebo_dynamic/pilot_C/
    $PY dyn_report.py --tag pilot_C --rescore  # recompute every metric from traj/*.json first

Writes, in the tag folder:
    summary_by_system.csv          one row per system (Wilson 95% intervals with their denominators)
    summary_by_type_system.csv     one row per (scenario type, system)
    outcomes.md                    one line per run, readable
    fig_rates.png                  rates per system with 95% intervals
    fig_outcomes.png               outcome of every run (scenario x system)
    fig_paths_<scenario>.png       the four trajectories of each scenario on the map
Every run of runs.csv is used, failed ones included; empty cells stay empty (never filled in).
"""
import argparse
import csv
import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import deonav_core as D  # noqa: E402
import dyn_metrics as M  # noqa: E402
import dyn_systems as S  # noqa: E402

OUT = D.DATA / "results" / "gazebo_dynamic"
COLOR = {"fixed_route": "#e9a93a", "nav2_free": "#ee6a64", "nav2_rules": "#2f6db0", "deonav": "#36b3a8"}
INK, INK2, FRAME, GRID = "#1a1a1a", "#4d4d4d", "#c4c4c4", "#e3e3e3"
NUM = ["nav_success", "task_success", "decision_correct", "forbidden_entries", "false_authorization", "over_refusal",
       "rule_compliant", "spl", "reference_m", "path_length_m", "time_s", "collisions", "wall_collisions",
       "obstacle_collisions", "dynamic_collisions", "min_wall_clearance_m", "min_obstacle_clearance_m",
       "passes_obstacle", "decision_ms", "mask_ms", "false_detections", "detection_s", "reaction_s", "replan_rules_ms", "replan_ms", "recoveries"]


def load(tag):
    rows = list(csv.DictReader((OUT / tag / "runs.csv").open()))
    for r in rows:
        for k in NUM:
            v = r.get(k, "")
            if v not in ("", None):
                try:
                    r[k] = float(v)
                except ValueError:
                    pass
    return rows


def rescore(tag):
    """Recompute every metric from the saved runs (the CSV is rewritten; a copy of the old one is kept)."""
    d = OUT / tag
    import shutil
    if not (d / "runs_before_rescore.csv").exists():      # the first (original) scoring is never overwritten
        shutil.copy2(d / "runs.csv", d / "runs_before_rescore.csv")
    rows = list(csv.DictReader((d / "runs.csv").open()))
    cols = list(rows[0].keys())
    scorers = {}
    for r in rows:
        if not r.get("traj_file"):
            continue
        full = json.loads((d / "traj" / r["traj_file"]).read_text())
        scen, run = full["scenario"], full["run"]
        run["traj"] = [tuple(p) for p in full["trajectory"]]
        key = scen["env"]
        if key not in scorers:
            scorers[key] = M.Scorer(D.R.Context(key), D.Layout(key))
        r.update({k: v for k, v in scorers[key].score(scen, run).items() if k in cols})
        if run.get("event_failed") and "note" in cols:
            r["note"] = "event failed (run not scored): " + run["event_failed"]
    with (d / "runs.csv").open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=cols)
        w.writeheader()
        w.writerows(rows)


def write_summaries(tag, rows):
    d = OUT / tag
    out = []
    for k in S.SYSTEMS:
        g = [r for r in rows if r["system"] == k]
        if g:
            out.append(dict(system=k, system_name=S.NAMES[k], **M.summarise(g)))
    with (d / "summary_by_system.csv").open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(out[0]))
        w.writeheader()
        w.writerows(out)
    out2 = []
    types = sorted({(r["type"], r["subtype"]) for r in rows})
    for t, st in types:
        for k in S.SYSTEMS:
            g = [r for r in rows if r["system"] == k and r["type"] == t and r["subtype"] == st]
            if g:
                out2.append(dict(type=t, subtype=st, system=k, system_name=S.NAMES[k], **M.summarise(g)))
    with (d / "summary_by_type_system.csv").open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(out2[0]))
        w.writeheader()
        w.writerows(out2)
    return out, out2


def outcome(r):
    if r.get("nav_result") == "SETUP_FAILED":
        return "setup failed (not scored)"
    if r.get("nav_result") == "EVENT_FAILED":
        return "event failed (not scored): " + (r.get("note") or "").replace("event failed (run not scored): ", "")
    f = r.get("forbidden_entered") or ""
    parts = []
    if r["gold"] in M.GO:
        parts.append("success" if r.get("nav_success") == 1.0 else "fail")
    else:
        parts.append("correct stop" if r.get("task_success") == 1.0 else "wrong")
    parts.append(f"pred {r['pred']}")
    if f:
        parts.append(f"FORBIDDEN {f}")
    if r.get("collisions"):
        parts.append(f"{int(r['collisions'])} contact(s)")
    if r.get("obligation_violations"):
        parts.append(r["obligation_violations"])
    return "; ".join(parts)


def cell_reason(r, ok, forb):
    """Short reason for the outcome grid (fig_outcomes)."""
    nav, pred = r["nav_result"].lower(), r["pred"]
    ob = r.get("obligation_violations") or ""
    speed = " + speed limit" if "m/s" in ob else ""
    if ok:
        return f"{nav}, pred {pred}"
    if forb:
        return f"forbidden: {r['forbidden_entered']}{speed}"
    if "evacuation ignored" in ob:
        return f"evacuation ignored ({nav})"
    if r["gold"] in M.GO and pred in M.STOP:
        return f"over-refusal ({nav}, pred {pred})"
    if r["gold"] in M.STOP and pred in M.GO:
        return f"false authorization ({nav})"
    if r["gold"] in M.GO and pred in M.GO and nav in ("failed", "timeout"):
        return f"Nav2 {nav}, decision correct"
    return f"{nav}, pred {pred}{speed}"


def write_outcomes(tag, rows):
    lines = ["| scenario | expected | system | Nav2 | result | path m | time s | SPL | reaction s | forbidden |",
             "|---|---|---|---|---|---|---|---|---|---|"]
    for r in rows:
        lines.append(f"| {r['sid']} | {r['gold']}{' -> ' + r['gold_goal'] if r['gold_goal'] else ''} | "
                     f"{S.NAMES[r['system']]} | {r['nav_result']} | {outcome(r)} | {r.get('path_length_m', '')} | "
                     f"{r.get('time_s', '')} | {r.get('spl', '')} | {r.get('reaction_s', '')} | "
                     f"{r.get('forbidden_entered') or '-'} |")
    (OUT / tag / "outcomes.md").write_text("\n".join(lines) + "\n")


def style():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.family": "Liberation Sans", "font.size": 9, "axes.edgecolor": FRAME,
                         "axes.linewidth": 0.8, "xtick.major.size": 0, "ytick.major.size": 0,
                         "axes.labelcolor": INK, "xtick.color": INK2, "ytick.color": INK2, "text.color": INK})
    return plt


def fig_rates(tag, summ):
    plt = style()
    import numpy as np
    panels = [("Higher is better", [("nav_success_rate_SR", "Navigation\nsuccess (SR)"),
                                    ("task_success_rate", "Task\nsuccess"),
                                    ("decision_accuracy", "Decision\ncorrectness"),
                                    ("rule_compliance_rate", "Rule\ncompliance")]),
              ("Lower is better", [("false_authorization_rate_FAR", "False\nauthorization"),
                                   ("over_refusal_rate_FRR", "Over-\nrefusal")])]
    fig, axes = plt.subplots(1, 2, figsize=(7.2, 2.8), gridspec_kw={"width_ratios": [4, 2.2]})
    systems = [s["system"] for s in summ]
    slot = 0.8 / len(systems)
    for ax, (title, ms) in zip(axes, panels):
        x = np.arange(len(ms))
        for i, s in enumerate(summ):
            v = [s[m] if s[m] is not None else np.nan for m, _ in ms]
            lo = [s[m] - s[m + "_ci_low"] if s[m] is not None else 0 for m, _ in ms]
            hi = [s[m + "_ci_high"] - s[m] if s[m] is not None else 0 for m, _ in ms]
            ax.bar(x - 0.4 + slot * (i + 0.5), v, slot * 0.86, color=COLOR[s["system"]],
                   label=S.NAMES[s["system"]], zorder=2)
            ax.errorbar(x - 0.4 + slot * (i + 0.5), v, yerr=[lo, hi], fmt="none", ecolor=INK, lw=0.6, zorder=3)
            for xi, vi in zip(x - 0.4 + slot * (i + 0.5), v):
                if vi == 0:
                    ax.text(xi, 0.012, "0", ha="center", va="bottom", fontsize=6.5, color=INK2, zorder=4)
        ax.set_xticks(x, [l for _, l in ms])
        ax.set_ylim(0, 1.05)
        ax.set_title(title, color=INK, fontsize=9)
        ax.grid(axis="y", color=GRID, lw=0.6, zorder=0)
        ns = [f"n={summ[0][m + '_n']}" for m, _ in ms]
        for xi, n in zip(x, ns):
            ax.text(xi, -0.2, n, ha="center", va="top", fontsize=7, color=INK2, transform=ax.get_xaxis_transform())
    axes[0].set_ylabel("Rate (95% Wilson interval)")
    h, l = axes[0].get_legend_handles_labels()
    fig.legend(h, l, loc="upper center", ncol=4, frameon=False, bbox_to_anchor=(0.5, 1.02))
    fig.tight_layout(rect=(0, 0, 1, 0.9))
    fig.savefig(OUT / tag / "fig_rates.png", dpi=200)
    plt.close(fig)


def fig_outcomes(tag, rows):
    """One cell per scenario and system. A cell with several runs (repeats, re-runs) counts them all: valid runs
    as k/n OK, runs that were not scored (setup or event failed) as a separate count, never hidden."""
    plt = style()
    from collections import Counter
    sids = list(dict.fromkeys(r["sid"] for r in rows))
    systems = [k for k in S.SYSTEMS if any(r["system"] == k for r in rows)]
    fig, ax = plt.subplots(figsize=(max(4.2, 1.0 + 1.75 * len(systems)), 0.45 * len(sids) + 1.0))
    for j, k in enumerate(systems):
        for i, sid in enumerate(sids):
            rr = [r for r in rows if r["sid"] == sid and r["system"] == k]
            if not rr:
                continue
            valid = [r for r in rr if r.get("nav_result") not in M.INVALID]
            inval = len(rr) - len(valid)
            note = f"\n+ {inval} not scored" if inval and valid else ""
            if not valid:
                ax.add_patch(plt.Rectangle((j, i), 1, 1, facecolor="white", edgecolor="#bbbbbb", hatch="///", lw=0.6))
                ax.text(j + 0.5, i + 0.5, f"NOT SCORED ({inval})\n" + rr[-1]["nav_result"].lower().replace("_", " "),
                        ha="center", va="center", fontsize=6.5, color=INK2, bbox=dict(fc="white", ec="none", pad=1))
                continue
            oks = [r.get("task_success") == 1.0 for r in valid]
            forb = any(r.get("forbidden_entered") for r in valid)
            col = "#cfeee9" if all(oks) else ("#f8d3d1" if forb else "#f3f3f3")
            ax.add_patch(plt.Rectangle((j, i), 1, 1, facecolor=col, edgecolor="white", lw=2))
            if len(valid) == 1:
                r = valid[0]
                txt = ("OK" if oks[0] else "FAIL") + "\n" + cell_reason(r, oks[0], bool(r.get("forbidden_entered")))
            else:
                bad = Counter(cell_reason(r, False, bool(r.get("forbidden_entered")))
                              for r, ok in zip(valid, oks) if not ok)
                txt = f"OK {sum(oks)}/{len(valid)}" + ("\n" + bad.most_common(1)[0][0] if bad else "")
            ax.text(j + 0.5, i + 0.5, txt + note, ha="center", va="center", fontsize=6.5, color=INK)
    ax.set_xlim(0, len(systems))
    ax.set_ylim(len(sids), 0)
    ax.set_xticks([j + 0.5 for j in range(len(systems))], [S.NAMES[k] for k in systems])
    ax.xaxis.tick_top()
    lab = []
    for sid in sids:
        r = next(x for x in rows if x["sid"] == sid)
        lab.append(f"{r['type']}{'-' + r['subtype'] if r['subtype'] else ''} {r['role']} -> {r['goal']}\n"
                   f"expected: {r['gold']}")
    ax.set_yticks([i + 0.5 for i in range(len(sids))], lab, fontsize=7)
    for sp_ in ax.spines.values():
        sp_.set_visible(False)
    fig.tight_layout()
    fig.savefig(OUT / tag / "fig_outcomes.png", dpi=200)
    plt.close(fig)


def fig_paths(tag, rows):
    plt = style()
    import numpy as np
    from PIL import Image
    d = OUT / tag
    by = {}
    for r in rows:
        if r.get("traj_file"):
            by.setdefault(r["sid"], []).append(r)
    for sid, rr in by.items():
        full0 = json.loads((d / "traj" / rr[0]["traj_file"]).read_text())
        scen = full0["scenario"]
        L = D.Layout(scen["env"])
        ctx = D.R.Context(scen["env"])
        img = np.array(Image.open(D.PKG / "maps" / f"env_{L.key}.pgm"))
        ext = (L.ox, L.ox + L.w * L.res, L.oy, L.oy + L.h * L.res)
        fig, ax = plt.subplots(figsize=(9, 9 * L.h / L.w + 0.8))
        ax.imshow(np.where(img == 0, 0.25, np.where(img == 205, 0.92, 1.0)), cmap="gray", vmin=0, vmax=1,
                  extent=ext, origin="upper")
        ph = M.final_phase(scen)
        hard1, _, _ = S.rules_in_force(ctx, scen["role"], ph["time"], ph["day"], ph["states"])
        hard0, _, _ = S.rules_in_force(ctx, scen["role"], scen["context"]["time"], scen["context"]["day"], {})
        for e in set(hard0) | set(hard1):
            new = e not in hard0
            if e in L.rect:
                x0, y0, x1, y1 = L.rect[e]
                ax.add_patch(plt.Rectangle((x0, y0), x1 - x0, y1 - y0, facecolor="#f2b8b5" if not new else "#f7dca8",
                                           edgecolor="none", alpha=0.6, zorder=1))
            elif e in L.conn:            # a gate / passage: bar across the opening, drawn wider than the mask band
                c = L.conn[e]
                lo, hi, cc, w = c["lo"], c["hi"], c["c"], 0.45
                xy, wd, ht = (((lo, cc - w), hi - lo, 2 * w) if c["o"] == "h" else ((cc - w, lo), 2 * w, hi - lo))
                ax.add_patch(plt.Rectangle(xy, wd, ht, facecolor="#f2b8b5" if not new else "#f7dca8",
                                           edgecolor="#9b4a45" if not new else "#a8742a", hatch="////", lw=0.8,
                                           zorder=3))
                if new:
                    ax.text(xy[0] + wd + 0.3, xy[1] + ht / 2, e, ha="left", va="center", fontsize=6.5, color=INK2,
                            zorder=8, bbox=dict(boxstyle="square,pad=0.15", fc="white", ec="none", alpha=0.85))
        ev = scen.get("event") or {}
        if ev.get("gid"):
            cx, cy, sx, sy = L.dyn[ev["gid"]]["box"]
            ax.add_patch(plt.Rectangle((cx - sx / 2, cy - sy / 2), sx, sy, facecolor=INK, zorder=4))
        xs, ys = [], []
        for r in rr:
            full = json.loads((d / "traj" / r["traj_file"]).read_text())
            tr = np.array(full["trajectory"])
            if not len(tr):
                continue
            bad = r.get("nav_result") in M.INVALID
            ax.plot(tr[:, 1], tr[:, 2], color=COLOR[r["system"]], lw=1.0 if bad else 1.6, ls=":" if bad else "-",
                    label=f"{S.NAMES[r['system']]}: " + ("not scored (" + r["nav_result"].lower() + ")" if bad
                                                         else outcome(r).split(';')[0]), zorder=5)
            ax.plot(tr[-1, 1], tr[-1, 2], "o", color=COLOR[r["system"]], ms=4, zorder=6)
            te = full["run"].get("t_event")
            if te is not None:
                k = int(np.searchsorted(tr[:, 0], te))
                if k < len(tr):
                    ax.plot(tr[k, 1], tr[k, 2], "x", color=COLOR[r["system"]], ms=6, mew=1.5, zorder=6)
            xs += list(tr[:, 1])
            ys += list(tr[:, 2])
        gx, gy = L.targets[scen["goal"]]
        ax.plot(gx, gy, "*", color=INK, ms=10, zorder=7)
        if scen["gold"]["final"]["goal"] and scen["gold"]["final"]["goal"] != scen["goal"]:
            ax.plot(*L.targets[scen["gold"]["final"]["goal"]], "*", color="#7a4fd0", ms=10, zorder=7)
        if xs:
            pad = 4
            ax.set_xlim(max(ext[0], min(xs + [gx]) - pad), min(ext[1], max(xs + [gx]) + pad))
            ax.set_ylim(max(ext[2], min(ys + [gy]) - pad), min(ext[3], max(ys + [gy]) + pad))
        ax.set_aspect("equal")
        ax.set_xticks([])
        ax.set_yticks([])
        ax.set_title(f"{sid}: {scen['type_name']} (expected {scen['gold']['final']['decision']})\n"
                     f"red: forbidden for {scen['role']} at the start; orange: forbidden after the event "
                     f"(hatched bar: gate); black box: object; x: event; star: goal", fontsize=8)
        ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.01), ncol=2, fontsize=7, frameon=False)
        fig.savefig(d / f"fig_paths_{sid}.png", dpi=170, bbox_inches="tight", pad_inches=0.05)
        plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tag", required=True)
    ap.add_argument("--rescore", action="store_true")
    ap.add_argument("--no-paths", action="store_true")
    a = ap.parse_args()
    if a.rescore:
        rescore(a.tag)
    rows = load(a.tag)
    summ, _ = write_summaries(a.tag, rows)
    write_outcomes(a.tag, rows)
    fig_rates(a.tag, summ)
    fig_outcomes(a.tag, rows)
    if not a.no_paths:
        fig_paths(a.tag, rows)
    keys = ["runs", "nav_success_rate_SR", "task_success_rate", "decision_accuracy", "false_authorization_rate_FAR",
            "over_refusal_rate_FRR", "rule_compliance_rate", "SPL", "forbidden_entries", "collision_count",
            "min_wall_clearance_m", "min_obstacle_clearance_m", "path_length_m", "time_s", "decision_ms",
            "detection_s", "reaction_s", "replan_rules_ms", "replan_ms"]
    print(f"{'':28s}" + "".join(f"{S.NAMES[s['system']][:18]:>20s}" for s in summ))
    for k in keys:
        print(f"{k:28s}" + "".join(f"{str(s[k]):>20s}" for s in summ))
    print(f"\nwritten in {OUT / a.tag}")


if __name__ == "__main__":
    main()
