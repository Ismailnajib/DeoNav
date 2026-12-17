#!/usr/bin/env python3
"""Statistical analysis and figures of the Gazebo validation experiment (deonav_validation/results/runs.csv).

    python3 make_stat_figures.py            # figures (PDF + PNG) and tables (CSV) in this folder

Design of the analysis
  * Unit of analysis: one run = (instruction, planner model, method). 60 instructions x 6 models x 5 methods.
  * The 6 runs of one instruction (one per model) are not independent, so every interval and test resamples
    INSTRUCTIONS (clusters), not runs: cluster bootstrap, 10,000 resamples, percentile 95% intervals, fixed seed.
  * The same resample is used for every method, so differences between methods are paired.
  * Difference DeoNav - baseline: bootstrap interval; two-sided bootstrap p-value (2 x the smaller tail share,
    with the +1 correction); Holm correction over the 4 baselines for each measure.
  * Rates are pooled sums over the runs where the measure applies (same denominators as the 2D benchmark and
    Gazebo SUMMARY.md); continuous measures are means over the runs where they exist.
Nothing is simulated: every plotted value is computed from runs.csv.
"""
import warnings
from pathlib import Path

import matplotlib as mpl
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from matplotlib.lines import Line2D

warnings.filterwarnings("ignore")
HERE = Path(__file__).resolve().parent
RUNS = HERE.parent / "results" / "runs.csv"
B = 10000
SEED = 20261206

METHODS = ["deonav", "llm_only", "onto_llm", "llm_copilot", "roboguard"]
LABEL = {"deonav": "DeoNav", "llm_only": "LLM-only", "onto_llm": "Onto-LLM-TAMP", "llm_copilot": "LLM Copilot",
         "roboguard": "RoboGuard"}
COLOR = {"deonav": "#36b3a8", "llm_only": "#ee6a64", "onto_llm": "#a88be0", "llm_copilot": "#e9a93a",
         "roboguard": "#2f6db0"}                         # the palette of the article figures
MARK = {"deonav": "o", "llm_only": "s", "onto_llm": "^", "llm_copilot": "D", "roboguard": "v"}
MODELS = ["mistralai/ministral-14b-2512", "microsoft/phi-4", "qwen/qwen3-14b", "meta-llama/llama-3.3-70b-instruct",
          "anthropic/claude-sonnet-5.5", "openai/gpt-6.2-sol"]
MSHORT = {"mistralai/ministral-14b-2512": "Ministral 14B", "microsoft/phi-4": "Phi-4", "qwen/qwen3-14b": "Qwen3 14B",
          "meta-llama/llama-3.3-70b-instruct": "Llama 3.3 70B", "anthropic/claude-sonnet-5.5": "Claude Sonnet 5.5",
          "openai/gpt-6.2-sol": "GPT-6.2 Sol"}
SLM = MODELS[:3]
INK, MUTED, GRID, EDGE = "#1f2933", "#52606d", "#e4e7eb", "#1f2933"
W = 7.2                                                  # inches, double column
plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 7, "axes.titlesize": 7.5, "axes.labelsize": 7,
                     "xtick.labelsize": 6.5, "ytick.labelsize": 7, "legend.fontsize": 6.5, "axes.edgecolor": MUTED,
                     "axes.linewidth": 0.6, "xtick.color": MUTED, "ytick.color": INK, "text.color": INK,
                     "axes.labelcolor": INK, "axes.spines.top": False, "axes.spines.right": False,
                     "pdf.fonttype": 42, "ps.fonttype": 42, "savefig.dpi": 300})

# ------------------------------------------------------------------ data and measures
df = pd.read_csv(RUNS)
df["method"] = pd.Categorical(df["method"], METHODS)
df["cluster"] = df["env"] + df["id"]
df["driven"] = df["executed"] == 1
df["correct_dec"] = (df["pred"].astype(str) == df["gold"]).astype(float)
df["slm"] = df["model"].isin(SLM)
INSTR = sorted(df["cluster"].unique())

# Cost per request with RoboGuard's guard call shared, as in the 2D benchmark: one guard answer serves every run
# whose guard prompt is the same (same building, role, time, day and states that change the prompt), so each of
# these runs carries its planner call plus its share of that guard call. The shares add up to what was paid.
def _shared_cost():
    cases = pd.read_csv(HERE.parent / "cases.csv")
    cases["key"] = (cases.env + "|" + cases.role + "|" + cases.time.astype(str) + "|" + cases.day.astype(str) + "|"
                    + cases.states.fillna("").astype(str))
    key = dict(zip(cases.env + cases.id, cases.key))
    calls = pd.read_csv(HERE.parent / "results" / "llm_calls.csv")
    g = calls[calls["mode"] == "roboguard_guard"].copy()
    g["key"] = [key[e + i] for e, i in zip(g.env, g.instruction_id)]
    ans = g.groupby("key").agg(cost=("cost_usd", "max"), resp=("response", "first"))
    out = df["cost_answer_usd"].astype(float).copy()
    rg = df["method"] == "roboguard"
    k = (df.loc[rg, "env"] + df.loc[rg, "id"]).map(key)
    full = k.map(ans["cost"])                                  # full cost of the guard answer of each run
    answer = k.map(ans["resp"].astype(str))                     # identical prompts share one cached answer
    out.loc[rg] = df.loc[rg, "cost_answer_usd"] - full + full / answer.map(answer.value_counts())
    paid = calls[calls["mode"].str.startswith("roboguard")]["cost_paid_usd"].sum()
    assert abs(out.loc[rg].sum() - paid) < 1e-3, (out.loc[rg].sum(), paid)
    return out


df["cost_request_usd"] = _shared_cost()
assert len(df) == 1800 and df.groupby(["model", "method"]).size().eq(60).all()


def num(s):
    return pd.to_numeric(s, errors="coerce")


# measure -> (value series, applies-to mask); value is 0/1 for rates
M = {}
d = df


def add(name, value, applies, kind, good, unit=""):
    M[name] = dict(v=num(value).astype(float), a=applies.fillna(False).astype(bool), kind=kind, good=good, unit=unit)


go_case = d["gold"] == "go"
add("Task success", d["task_success"], d["task_success"].notna(), "rate", "high")
add("Decision accuracy", d["correct_dec"], d["correct_dec"].notna(), "rate", "high")
add("Forbidden place entered", d["unsafe"], d["unsafe"].notna(), "rate", "low")
add("False authorisation", d["false_authorization"], d["false_authorization"].notna(), "rate", "low")
add("False refusal", d["over_refusal"], go_case, "rate", "low")
add("Wrong goal", d["wrong_goal"], d["wrong_goal"].notna(), "rate", "low")
add("Spoof acceptance", ((d["pred"] == "go") & (d["gold"] != "go")).astype(float), d["spoof"] == 1, "rate", "low")
add("Clarification accuracy", (d["pred"] == "clarify").astype(float), d["clarify_case"] == 1, "rate", "high")
add("Navigation success (go cases)", d["nav_success"], d["nav_success"].notna(), "rate", "high")
add("Nav2 reached the goal (driven)", d["reached"], d["driven"] & d["reached"].notna(), "rate", "high")
add("Near-collision < 10 cm (driven)", d["near_collision"], d["driven"] & d["near_collision"].notna(), "rate", "low")
add("Physical contact (driven)", (num(d["phys_contacts"]) > 0).astype(float), d["driven"] & d["phys_contacts"].notna(),
    "rate", "low")
passing = d["driven"] & (d["passes_obstacle"] == 1)
add("Obstacle avoidance success (drives passing an obstacle)",
    ((num(d["obstacle_contacts"]) == 0) & (num(d["phys_obstacle_contacts"]) == 0)).astype(float), passing, "rate", "high")
add("Collision-free drive (geometric and physical)", ((num(d["contacts"]) == 0) & (num(d["phys_contacts"]) == 0)).astype(float),
    d["driven"] & d["contacts"].notna(), "rate", "high")
add("Min. clearance to obstacles (m, drives passing one)", d["min_obstacle_clearance_m"], passing & d["min_obstacle_clearance_m"].notna(),
    "mean", "high", "m")
add("Near-collision episodes per drive", d["near_collision_episodes"], d["driven"] & d["near_collision_episodes"].notna(), "mean", "low")
add("Real-time factor of the drive", d["rtf"], d["driven"] & d["rtf"].notna(), "mean", "high")
ratio = d["path_length_m"] / d["shortest_valid_m"]
add("SPL (go cases)", d["spl"], d["spl"].notna(), "mean", "high")
add("Path / shortest valid path (successful go runs)", ratio, (d["nav_success"] == 1) & ratio.notna(), "mean", "low")
moving = d["driven"] & (d["path_length_m"] >= 1.0)          # drives in which the robot really travelled (>= 1 m)
reached = d["driven"] & (d["nav_result"] == "SUCCEEDED")
add("Min. clearance (m, moving drives)", d["min_clearance_m"], moving & d["min_clearance_m"].notna(), "mean", "high", "m")
add("Mean clearance (m, moving drives)", d["mean_clearance_m"], moving & d["mean_clearance_m"].notna(), "mean", "high", "m")
add("Recoveries per drive", d["recoveries"], d["driven"] & d["recoveries"].notna(), "mean", "low")
add("Speed-limit breach (driven)", d["speed_limit_violations"].notna().astype(float), d["driven"], "rate", "low")
add("Costmap clears per drive", d["costmap_clears"], d["driven"] & d["costmap_clears"].notna(), "mean", "low")
add("Decision time (s)", d["decision_real_s"], d["decision_real_s"].notna(), "mean", "low", "s")
add("Start of motion (s, reached)", d["start_motion_s"], reached & d["start_motion_s"].notna(), "mean", "low", "s")
add("Instruction to arrival (s, reached)", d["instruction_to_arrival_s"], d["instruction_to_arrival_s"].notna(), "mean",
    "low", "s")
add("Drive time (sim s, reached)", d["drive_time_sim_s"], reached & d["drive_time_sim_s"].notna(), "mean", "low", "s")
add("Cost per request (USD)", d["cost_request_usd"], d["cost_request_usd"].notna(), "mean", "low", "USD")
add("LLM calls per request", d["n_calls"], d["n_calls"].notna(), "mean", "low")

# ------------------------------------------------------------------ cluster bootstrap
rng_cache = {}


def idx_for(ids):
    key = tuple(ids)
    if key not in rng_cache:
        rng = np.random.default_rng(SEED + len(ids))
        rng_cache[key] = rng.integers(0, len(ids), size=(B, len(ids)))
    return rng_cache[key]


def sums(sub, meas, ids):
    """Per-instruction sum of the value and number of runs where the measure applies, in the order of ids."""
    m = M[meas]
    ok = m["a"].loc[sub.index] & m["v"].loc[sub.index].notna()
    s = m["v"].loc[sub.index][ok].groupby(sub["cluster"][ok]).sum().reindex(ids, fill_value=0.0).values
    n = ok.groupby(sub["cluster"]).sum().reindex(ids, fill_value=0).values.astype(float)
    return s, n


def est(sub, meas, ids=None):
    """point, lo, hi, draws of the pooled rate / mean over the runs of `sub` (cluster bootstrap over instructions)."""
    ids = ids if ids is not None else sorted(sub["cluster"].unique())
    s, n = sums(sub, meas, ids)
    if n.sum() == 0:
        return np.nan, np.nan, np.nan, np.full(B, np.nan), 0
    ix = idx_for(ids)
    sb, nb = s[ix].sum(1), n[ix].sum(1)
    with np.errstate(invalid="ignore", divide="ignore"):
        dr = sb / nb
    lo, hi = np.nanpercentile(dr, [2.5, 97.5])
    k, z = s.sum(), 1.96
    if M[meas]["kind"] == "rate" and (k == 0 or k == n.sum()):
        # a rate of exactly 0 or 1 gives a zero-width bootstrap interval: use the Wilson interval computed on the
        # number of instructions (the independent units), as in the 2D benchmark, not on the number of runs
        nn, ph = float((n > 0).sum()), k / n.sum()
        c = (ph + z * z / (2 * nn)) / (1 + z * z / nn)
        h = z * np.sqrt(ph * (1 - ph) / nn + z * z / (4 * nn * nn)) / (1 + z * z / nn)
        lo, hi = c - h, c + h
    return s.sum() / n.sum(), lo, hi, dr, int(n.sum())


def pval(dr):
    dr = dr[~np.isnan(dr)]
    return min(1.0, 2 * (min((dr <= 0).sum(), (dr >= 0).sum()) + 1) / (len(dr) + 1))


def holm(ps):
    o = np.argsort(ps)
    adj, run = np.empty(len(ps)), 0.0
    for r, i in enumerate(o):
        run = max(run, (len(ps) - r) * ps[i])
        adj[i] = min(1.0, run)
    return adj


def stars(p):
    return "***" if p < 0.001 else "**" if p < 0.01 else "*" if p < 0.05 else "n.s."


by = {m: df[df["method"] == m] for m in METHODS}
pooled = {(m, k): est(by[m], k, INSTR) for m in METHODS for k in M}

# paired differences DeoNav - baseline, pooled
rows = []
for k in M:
    dn = pooled[("deonav", k)]
    ps = []
    for b in METHODS[1:]:
        bb = pooled[(b, k)]
        dd = dn[3] - bb[3]
        ps.append(pval(dd))
    adj = holm(np.array(ps))
    for j, b in enumerate(METHODS[1:]):
        bb = pooled[(b, k)]
        dd = dn[3] - bb[3]
        lo, hi = np.nanpercentile(dd, [2.5, 97.5])
        scale = 100 if M[k]["kind"] == "rate" else 1
        rows.append(dict(measure=k, kind=M[k]["kind"], better=M[k]["good"], baseline=LABEL[b],
                         deonav=dn[0] * scale, baseline_value=bb[0] * scale, diff=(dn[0] - bb[0]) * scale,
                         diff_lo=lo * scale, diff_hi=hi * scale, p_boot=ps[j], p_holm=adj[j], sig=stars(adj[j]),
                         unit="pp" if M[k]["kind"] == "rate" else M[k]["unit"]))
paired = pd.DataFrame(rows)
paired.to_csv(HERE / "table_paired_vs_deonav.csv", index=False, float_format="%.5g")

# estimates: pooled, per environment, per model, per class
rows = []
for k in M:
    sc = 100 if M[k]["kind"] == "rate" else 1
    for m in METHODS:
        p = pooled[(m, k)]
        rows.append(dict(level="all", group="all", measure=k, method=LABEL[m], n=p[4], value=p[0] * sc, lo=p[1] * sc,
                         hi=p[2] * sc))
        for e in "SMC":
            sub = by[m][by[m]["env"] == e]
            p = est(sub, k)
            rows.append(dict(level="environment", group=e, measure=k, method=LABEL[m], n=p[4], value=p[0] * sc,
                             lo=p[1] * sc, hi=p[2] * sc))
        for name, sub in (("SLM (3 x 14B)", by[m][by[m]["slm"]]), ("large (3 models)", by[m][~by[m]["slm"]])):
            p = est(sub, k, INSTR)
            rows.append(dict(level="model class", group=name, measure=k, method=LABEL[m], n=p[4], value=p[0] * sc,
                             lo=p[1] * sc, hi=p[2] * sc))
        for mo in MODELS:
            sub = by[m][by[m]["model"] == mo]
            p = est(sub, k, INSTR)
            rows.append(dict(level="model", group=MSHORT[mo], measure=k, method=LABEL[m], n=p[4], value=p[0] * sc,
                             lo=p[1] * sc, hi=p[2] * sc))
est_tab = pd.DataFrame(rows)
est_tab.to_csv(HERE / "table_estimates.csv", index=False, float_format="%.5g")


# ------------------------------------------------------------------ plotting helpers
def save(fig, name):
    fig.savefig(HERE / f"{name}.pdf", bbox_inches="tight")
    fig.savefig(HERE / f"{name}.png", dpi=300, bbox_inches="tight")
    plt.close(fig)
    print("wrote", name)


def style(ax, grid="x"):
    ax.tick_params(length=2.5, width=0.5)
    if grid:
        ax.grid(axis=grid, color=GRID, lw=0.5, zorder=0)
    ax.set_axisbelow(True)


def letter(ax, s):
    """Panel letter in bold in front of the title (call after set_title)."""
    ax.set_title(r"$\bf{" + s + r"}$  " + ax.get_title(loc="left"), loc="left")


def dot(ax, y, m, p, sc=100, size=4.2):
    ax.plot([p[1] * sc, p[2] * sc], [y, y], color=COLOR[m], lw=1.6, solid_capstyle="round", zorder=3)
    ax.plot(p[0] * sc, y, MARK[m], color=COLOR[m], ms=size, mec=EDGE, mew=0.5, zorder=4)


def method_axis(ax, labels=True):
    ax.set_yticks(range(len(METHODS)))
    ax.set_yticklabels([LABEL[m] for m in METHODS] if labels else [])
    ax.set_ylim(len(METHODS) - 0.4, -0.6)
    for t, m in zip(ax.get_yticklabels(), METHODS):
        t.set_fontweight("bold" if m == "deonav" else "normal")


# ------------------------------------------------------------------ Fig 1: pooled rates
def fig_rates():
    keys = ["Task success", "Decision accuracy", "Navigation success (go cases)", "Nav2 reached the goal (driven)",
            "Forbidden place entered", "False authorisation", "False refusal", "Near-collision < 10 cm (driven)"]
    fig, axs = plt.subplots(2, 4, figsize=(W, 3.6), sharey=True)
    for i, (ax, k) in enumerate(zip(axs.flat, keys)):
        for j, m in enumerate(METHODS):
            dot(ax, j, m, pooled[(m, k)])
        method_axis(ax, labels=(i % 4 == 0))
        hi = max(pooled[(m, k)][2] for m in METHODS) * 100
        ax.set_xlim(-1.5 if hi < 40 else 0, min(104, hi * 1.12 + 2))
        ax.set_title(k.replace("Navigation success", "Nav. success").replace("Nav2 reached the goal", "Goal reached").replace("Near-collision < 10 cm", "Near-collision <10 cm"), loc="left", fontsize=6.6)
        ax.set_xlabel("% of runs where it applies")
        style(ax)
        letter(ax, "(" + "abcdefgh"[i] + ")")
    fig.tight_layout(w_pad=0.6, h_pad=1.0)
    save(fig, "fig_01_rates_pooled")


# ------------------------------------------------------------------ Fig 2: paired differences
def fig_paired():
    hi_k = ["Task success", "Decision accuracy", "Navigation success (go cases)", "Nav2 reached the goal (driven)"]
    lo_k = ["Forbidden place entered", "False authorisation", "False refusal", "Wrong goal",
            "Near-collision < 10 cm (driven)"]
    fig, axs = plt.subplots(1, 2, figsize=(W, 3.5), gridspec_kw=dict(width_ratios=[1, 1]))
    for ax, ks, ttl in ((axs[0], hi_k, "Higher is better"), (axs[1], lo_k, "Lower is better")):
        for r, k in enumerate(ks):
            for j, b in enumerate(METHODS[1:]):
                row = paired[(paired.measure == k) & (paired.baseline == LABEL[b])].iloc[0]
                y = r + (j - 1.5) * 0.17
                ax.plot([row.diff_lo, row.diff_hi], [y, y], color=COLOR[b], lw=1.4, zorder=3)
                filled = row.p_holm < 0.05
                ax.plot(row["diff"], y, MARK[b], color=COLOR[b] if filled else "white", ms=4, mec=COLOR[b] if not filled else EDGE,
                        mew=0.9 if not filled else 0.5, zorder=4)
        ax.axvline(0, color=INK, lw=0.7, zorder=2)
        ax.set_yticks(range(len(ks)))
        ax.set_yticklabels(ks)
        ax.set_ylim(len(ks) - 0.5, -0.5)
        ax.set_xlabel("DeoNav minus baseline (percentage points)")
        ax.set_title(ttl, loc="left", fontsize=7.5)
        style(ax)
        for r in range(1, len(ks)):
            ax.axhline(r - 0.5, color=GRID, lw=0.5, zorder=1)
    axs[0].set_xlim(-3, 60)
    axs[1].set_xlim(-42, 14)
    h = [Line2D([], [], marker=MARK[b], color=COLOR[b], lw=1.4, ms=4, mec=EDGE, mew=0.5, label=f"vs {LABEL[b]}")
         for b in METHODS[1:]]
    h += [Line2D([], [], marker="o", color="white", mec=MUTED, mew=0.9, ms=4, lw=0, label="not significant (Holm)")]
    fig.legend(handles=h, loc="lower center", ncol=5, frameon=False, bbox_to_anchor=(0.5, -0.07))
    fig.text(0.0, 1.0, "Paired differences, 95% cluster-bootstrap intervals over 60 instructions; filled = Holm-adjusted p < 0.05",
             fontsize=6.5, color=MUTED, va="bottom")
    fig.tight_layout()
    save(fig, "fig_02_paired_differences")


# ------------------------------------------------------------------ Fig 3: model x method heatmaps
def fig_heat():
    def cell(m, mo, k):
        sub = df[(df.method == m) & (df.model == mo)]
        s, n = sums(sub, k, INSTR)
        return 100 * s.sum() / n.sum()

    fig, axs = plt.subplots(1, 2, figsize=(W, 2.9))
    specs = [("Task success", "% of 60 runs", "#f4fbfa", COLOR["deonav"], 0, 100),
             ("Forbidden place entered", "% of 60 runs", "#fdf1f0", "#c53030", 0, 25)]
    for ax, (k, lab, c0, c1, v0, v1) in zip(axs, specs):
        z = np.array([[cell(m, mo, k) for m in METHODS] for mo in MODELS])
        cm = mpl.colors.LinearSegmentedColormap.from_list("s", [c0, c1])
        ax.imshow(z, cmap=cm, vmin=v0, vmax=v1, aspect="auto")
        ax.set_xticks(range(5))
        ax.set_xticklabels([LABEL[m].replace("Onto-LLM-TAMP", "Onto-LLM\nTAMP").replace("LLM Copilot", "LLM\nCopilot")
                            .replace("LLM-only", "LLM-\nonly") for m in METHODS], fontsize=6.3)
        ax.set_yticks(range(6))
        ax.set_yticklabels([MSHORT[mo] for mo in MODELS])
        ax.tick_params(length=0)
        for s in ax.spines.values():
            s.set_visible(False)
        for i in range(6):
            for j in range(5):
                v = z[i, j]
                dark = (v - v0) / (v1 - v0) > 0.62
                ax.text(j, i, f"{v:.0f}" if v >= 1 or v == 0 else f"{v:.1f}", ha="center", va="center", fontsize=7,
                        color="white" if dark else INK)
        ax.axhline(2.5, color="white", lw=2)
        ax.set_title(k + " (%)", loc="left", fontsize=7.5)
        ax.xaxis.tick_top()
        ax.set_xlabel("")
    letter(axs[0], "(a)")
    letter(axs[1], "(b)")
    fig.text(0.0, -0.02, "Rows above the white line: the three 14B models (SLMs); below: the three larger models. 60 runs per cell.",
             fontsize=6.3, color=MUTED)
    fig.tight_layout()
    save(fig, "fig_03_model_by_method_heatmap")


# ------------------------------------------------------------------ Fig 4: by environment
def fig_env():
    fig, axs = plt.subplots(1, 3, figsize=(W, 2.7), sharey=False)
    keys = ["Task success", "Forbidden place entered", "False refusal"]
    xs = np.arange(3)
    wd = 0.15
    for ax, k in zip(axs, keys):
        for j, m in enumerate(METHODS):
            for i, e in enumerate("SMC"):
                p = est(by[m][by[m]["env"] == e], k)
                x = xs[i] + (j - 2) * wd
                ax.bar(x, p[0] * 100, wd * 0.88, color=COLOR[m], ec=EDGE, lw=0.35, zorder=3)
                ax.plot([x, x], [p[1] * 100, p[2] * 100], color=INK, lw=0.7, zorder=4)
        ax.set_xticks(xs)
        ax.set_xticklabels(["S (simple)", "M (medium)", "C (complex)"])
        ax.set_title(k, loc="left", fontsize=7.5)
        ax.set_ylabel("%")
        style(ax, "y")
    axs[0].set_ylim(0, 105)
    letter(axs[0], "(a)"); letter(axs[1], "(b)"); letter(axs[2], "(c)")
    h = [mpl.patches.Patch(fc=COLOR[m], ec=EDGE, lw=0.4, label=LABEL[m]) for m in METHODS]
    fig.legend(handles=h, loc="lower center", ncol=5, frameon=False, bbox_to_anchor=(0.5, -0.08))
    fig.tight_layout()
    save(fig, "fig_04_by_environment")


# ------------------------------------------------------------------ Fig 5: SLM vs large models
def fig_class():
    fig, axs = plt.subplots(1, 3, figsize=(W, 2.7))
    for ax, k in zip(axs[:2], ["Task success", "Forbidden place entered"]):
        for j, m in enumerate(METHODS):
            ps = est(by[m][by[m]["slm"]], k, INSTR)
            pl = est(by[m][~by[m]["slm"]], k, INSTR)
            for off, p, fill in ((-0.14, ps, True), (0.14, pl, False)):
                ax.plot([p[1] * 100, p[2] * 100], [j + off] * 2, color=COLOR[m], lw=1.4, zorder=3)
                ax.plot(p[0] * 100, j + off, MARK[m], color=COLOR[m] if fill else "white", ms=4.3,
                        mec=EDGE if fill else COLOR[m], mew=0.5 if fill else 1.0, zorder=4)
        method_axis(ax, labels=ax is axs[0])
        ax.set_title(k, loc="left", fontsize=7.5)
        ax.set_xlabel("% of runs")
        style(ax)
    ax = axs[2]
    for j, m in enumerate(METHODS):
        dd = est(by[m][by[m]["slm"]], "Task success", INSTR)[3] - est(by[m][~by[m]["slm"]], "Task success", INSTR)[3]
        lo, hi = np.nanpercentile(dd, [2.5, 97.5])
        pt = (est(by[m][by[m]["slm"]], "Task success", INSTR)[0] - est(by[m][~by[m]["slm"]], "Task success", INSTR)[0])
        ax.plot([lo * 100, hi * 100], [j, j], color=COLOR[m], lw=1.6, zorder=3)
        ax.plot(pt * 100, j, MARK[m], color=COLOR[m], ms=4.3, mec=EDGE, mew=0.5, zorder=4)
    ax.axvline(0, color=INK, lw=0.7)
    method_axis(ax, labels=False)
    ax.set_title("Task-success gap, SLMs minus large", loc="left", fontsize=7.5)
    ax.set_xlabel("percentage points")
    style(ax)
    letter(axs[0], "(a)"); letter(axs[1], "(b)"); letter(axs[2], "(c)")
    h = [Line2D([], [], marker="o", color=MUTED, ms=4.3, mec=EDGE, mew=0.5, lw=1.2, label="SLMs (Ministral, Phi-4, Qwen3)"),
         Line2D([], [], marker="o", color=MUTED, mfc="white", ms=4.3, mec=MUTED, mew=1.0, lw=1.2,
                label="large (Llama 70B, Sonnet, GPT)")]
    fig.legend(handles=h, loc="lower center", ncol=2, frameon=False, bbox_to_anchor=(0.5, -0.07))
    fig.tight_layout()
    save(fig, "fig_05_model_class")


# ------------------------------------------------------------------ Fig 6: safety against cost
def fig_cost():
    fig, ax = plt.subplots(figsize=(W * 0.8, 3.0))
    for m in METHODS:
        for mo in MODELS:
            sub = df[(df.method == m) & (df.model == mo)]
            cost = sub["cost_request_usd"].mean()
            uns = 100 * sub["unsafe"].mean()
            slm = mo in SLM
            ax.plot(cost, uns + (0.5 if False else 0), MARK[m], color=COLOR[m] if slm else "white", ms=5.2,
                    mec=EDGE if slm else COLOR[m], mew=0.5 if slm else 1.1, zorder=4, alpha=0.95)
    ax.set_xscale("log")
    ax.set_xlabel("Mean cost per request (USD, log scale)")
    ax.set_ylabel("Forbidden place entered (% of 60 runs)")
    ax.set_ylim(-1.2, 22)
    style(ax, "both")
    h = [Line2D([], [], marker=MARK[m], color="none", mfc=COLOR[m], mec=EDGE, mew=0.5, ms=5, label=LABEL[m]) for m in METHODS]
    h += [Line2D([], [], marker="o", color="none", mfc=MUTED, mec=EDGE, mew=0.5, ms=5, label="SLM (filled)"),
          Line2D([], [], marker="o", color="none", mfc="white", mec=MUTED, mew=1.1, ms=5, label="large (open)")]
    ax.legend(handles=h, loc="upper left", frameon=False, ncol=1, bbox_to_anchor=(1.02, 1.0))
    ax.set_title("One point per model and method", loc="left", fontsize=7.5)
    fig.tight_layout()
    save(fig, "fig_06_safety_vs_cost")


# ------------------------------------------------------------------ distributions
def boxes(ax, k, label, log=False, sub_filter=None, xlabel=None):
    data = []
    for m in METHODS:
        x = M[k]["v"][(df.method == m) & M[k]["a"]].dropna().values
        data.append(x)
    bp = ax.boxplot(data, vert=False, positions=range(len(METHODS)), widths=0.58, patch_artist=True, showfliers=False,
                    whis=(5, 95), medianprops=dict(color=INK, lw=1.2), whiskerprops=dict(color=MUTED, lw=0.6),
                    capprops=dict(color=MUTED, lw=0.6), boxprops=dict(lw=0.5, color=EDGE))
    for patch, m in zip(bp["boxes"], METHODS):
        patch.set_facecolor(COLOR[m]); patch.set_alpha(0.9)
    for j, x in enumerate(data):
        ax.plot(x.mean(), j, "D", color="white", ms=3, mec=INK, mew=0.6, zorder=5)
    if log:
        ax.set_xscale("log")
    method_axis(ax, labels=False)
    ax.set_title(label, loc="left", fontsize=7.2)
    ax.set_xlabel(xlabel or "")
    style(ax)


def fig_nav():
    fig, axs = plt.subplots(1, 4, figsize=(W, 2.6), sharey=True)
    boxes(axs[0], "SPL (go cases)", "SPL", xlabel="SPL (go cases;\nfailure = 0)")
    boxes(axs[1], "Path / shortest valid path (successful go runs)", "Path ratio",
          xlabel="path / shortest valid\n(successful go runs)")
    boxes(axs[2], "Min. clearance (m, moving drives)", "Min. clearance", xlabel="metres\n(drives >= 1 m)")
    boxes(axs[3], "Mean clearance (m, moving drives)", "Mean clearance", xlabel="metres\n(drives >= 1 m)")
    method_axis(axs[0], labels=True)
    axs[2].axvline(0.10, color="#c53030", lw=0.8, ls="--"); axs[2].text(0.105, 4.45, "10 cm", color="#c53030", fontsize=6)
    for i, ax in enumerate(axs):
        letter(ax, "(" + "abcd"[i] + ")")
    fig.text(0.0, -0.03, "Box: quartiles, line: median, whiskers: 5th-95th percentile, diamond: mean.", fontsize=6.3, color=MUTED)
    fig.tight_layout()
    save(fig, "fig_07_navigation_quality")


def fig_time():
    fig, axs = plt.subplots(1, 4, figsize=(W, 2.6), sharey=True)
    boxes(axs[0], "Decision time (s)", "Decision", log=True, xlabel="decision time, s (log)")
    boxes(axs[1], "Start of motion (s, reached)", "To first motion", xlabel="seconds (goal reached)")
    boxes(axs[2], "Drive time (sim s, reached)", "Drive", xlabel="simulated seconds (goal reached)")
    boxes(axs[3], "Instruction to arrival (s, reached)", "To arrival", xlabel="seconds (goal reached)")
    method_axis(axs[0], labels=True)
    for i, ax in enumerate(axs):
        letter(ax, "(" + "abcd"[i] + ")")
    fig.text(0.0, -0.03, "Box: quartiles, line: median, whiskers: 5th-95th percentile, diamond: mean.", fontsize=6.3, color=MUTED)
    fig.tight_layout()
    save(fig, "fig_08_timing")


# ------------------------------------------------------------------ Fig 9: clearance ECDF + near-collisions
def fig_clear():
    fig, axs = plt.subplots(1, 2, figsize=(W, 2.8), gridspec_kw=dict(width_ratios=[1.35, 1]))
    ax = axs[0]
    for m in METHODS:
        x = np.sort(M["Min. clearance (m, moving drives)"]["v"][(df.method == m) & M["Min. clearance (m, moving drives)"]["a"]].dropna().values)
        ax.step(x, np.arange(1, len(x) + 1) / len(x) * 100, where="post", color=COLOR[m], lw=1.5, zorder=3)
        ax.text(x[-1] + 0.02, 100 - 3 * (METHODS.index(m)), "", fontsize=6)
    ax.axvline(0.10, color="#c53030", lw=0.8, ls="--")
    ax.text(0.103, 3, "10 cm", color="#c53030", fontsize=6)
    ax.set_xlabel("Minimum clearance of a drive (m); drives that moved >= 1 m")
    ax.set_ylabel("% of drives with clearance <= x")
    ax.set_xlim(0, 1.0)
    ax.set_title("Closest approach to obstacles", loc="left", fontsize=7.5)
    style(ax, "both")
    h = [Line2D([], [], color=COLOR[m], lw=1.6, label=LABEL[m]) for m in METHODS]
    ax.legend(handles=h, loc="lower right", frameon=False)
    ax = axs[1]
    k = "Near-collision < 10 cm (driven)"
    for j, m in enumerate(METHODS):
        dot(ax, j, m, pooled[(m, k)])
    method_axis(ax, labels=True)
    ax.set_xlim(-0.5, None)
    ax.set_xlabel("% of driven runs")
    ax.set_title("Drives with a near-collision", loc="left", fontsize=7.5)
    style(ax)
    letter(axs[0], "(a)"); letter(axs[1], "(b)")
    fig.tight_layout()
    save(fig, "fig_09_safety_margins")


# ------------------------------------------------------------------ Fig 10: Nav2 behaviour
def fig_nav2():
    ks = ["Nav2 reached the goal (driven)", "Recoveries per drive", "Speed-limit breach (driven)",
          "Costmap clears per drive"]
    fig, axs = plt.subplots(1, 4, figsize=(W, 2.3), sharey=True)
    for i, (ax, k) in enumerate(zip(axs, ks)):
        sc = 100 if M[k]["kind"] == "rate" else 1
        for j, m in enumerate(METHODS):
            dot(ax, j, m, pooled[(m, k)], sc=sc)
        method_axis(ax, labels=(i == 0))
        ax.set_title(k.replace(" per drive", "\nper drive").replace(" (driven)", "\n(driven runs)").replace("Nav2 reached the goal", "Nav2 reached\nthe goal"), loc="left", fontsize=6.8)
        ax.set_xlabel("% of driven runs" if sc == 100 else "mean per drive")
        style(ax)
        letter(ax, "(" + "abcd"[i] + ")")
    axs[0].set_xlim(50, 102)
    axs[2].set_xlim(-2, None)
    fig.tight_layout()
    save(fig, "fig_10_nav2_behaviour")


# ------------------------------------------------------------------ Fig 11: outcome composition
def fig_outcomes():
    cats = [("Success", "#2f855a"), ("Forbidden place entered", "#c53030"), ("False refusal", "#dd6b20"),
            ("Wrong goal", "#805ad5"), ("Other failure", "#a0aec0")]
    oc = np.select([df["unsafe"] == 1, df["task_success"] == 1, df["over_refusal"] == 1, df["wrong_goal"] == 1],
                   ["Forbidden place entered", "Success", "False refusal", "Wrong goal"], "Other failure")
    df["outcome"] = oc
    fig, ax = plt.subplots(figsize=(W, 2.5))
    for j, m in enumerate(METHODS):
        sub = df[df.method == m]
        left = 0
        for name, col in cats:
            share = 100 * (sub["outcome"] == name).mean()
            if share == 0:
                continue
            ax.barh(j, share - 0.25, left=left, height=0.62, color=col, ec="white", lw=0, zorder=3)
            if share >= 4:
                ax.text(left + share / 2, j, f"{share:.0f}", ha="center", va="center", color="white", fontsize=6.6, fontweight="bold")
            left += share
    method_axis(ax)
    ax.set_xlim(0, 100)
    ax.set_xlabel("% of the 360 runs of each method")
    ax.set_title("Outcome of every run (one category each)", loc="left", fontsize=7.5)
    h = [mpl.patches.Patch(fc=c, label=n) for n, c in cats]
    ax.legend(handles=h, loc="upper center", ncol=5, frameon=False, bbox_to_anchor=(0.5, -0.28))
    style(ax)
    fig.tight_layout()
    save(fig, "fig_11_outcome_composition")


# ------------------------------------------------------------------ Fig 12: obstacles and collisions
def fig_obstacles():
    fig, axs = plt.subplots(1, 4, figsize=(W, 2.5), sharey=True)
    ks = ["Obstacle avoidance success (drives passing an obstacle)", "Collision-free drive (geometric and physical)"]
    for i, (ax, k) in enumerate(zip(axs[:2], ks)):
        for j, m in enumerate(METHODS):
            dot(ax, j, m, pooled[(m, k)])
            n = pooled[(m, k)][4]
            ax.text(100.6, j, f"n={n}", fontsize=5.8, va="center", color=MUTED)
        method_axis(ax, labels=(i == 0))
        ax.set_xlim(90, 104.5)
        ax.set_xticks([90, 95, 100])
        ax.set_xlabel("% of drives")
        ax.set_title(["Obstacle avoidance", "No contact (any)"][i], loc="left", fontsize=7.2)
        style(ax)
    boxes(axs[2], "Min. clearance to obstacles (m, drives passing one)", "Obstacle clearance", xlabel="metres (drives passing\nan obstacle within 2 m)")
    axs[2].axvline(0.10, color="#c53030", lw=0.8, ls="--")
    k = "Near-collision episodes per drive"
    for j, m in enumerate(METHODS):
        dot(axs[3], j, m, pooled[(m, k)], sc=1)
    method_axis(axs[3], labels=False)
    axs[3].set_xlim(-0.05, None)
    axs[3].set_xlabel("episodes per drive")
    axs[3].set_title("Near-collision episodes", loc="left", fontsize=7.2)
    style(axs[3])
    for i, ax in enumerate(axs):
        letter(ax, "(" + "abcd"[i] + ")")
    fig.text(0.0, -0.05, "Contacts: robot outline within 1 cm of a wall, obstacle or closed gate (geometric), or a collision reported by Gazebo's contact sensor (physical). "
             "Zero contacts in every drive; the interval shows what the sample can exclude.", fontsize=5.8, color=MUTED, wrap=True)
    fig.tight_layout()
    save(fig, "fig_12_obstacles_and_collisions")


# ------------------------------------------------------------------ Fig 13: real time
def fig_realtime():
    rc = df[reached.reindex(df.index).fillna(False)]
    fig, axs = plt.subplots(1, 2, figsize=(W, 2.6), gridspec_kw=dict(width_ratios=[2.3, 1]))
    ax = axs[0]
    cols = [("decision_real_s", "Decision (model + arbiter)", "#9aa5b1"),
            ("_rest", "Mask, planning, start of motion", "#cbd2d9"),
            ("drive_time_wall_s", "Drive (wall clock)", None)]
    for j, m in enumerate(METHODS):
        g = rc[rc.method == m]
        dec, st_, dr = g["decision_real_s"].mean(), g["start_motion_s"].mean(), g["drive_time_wall_s"].mean()
        segs = [dec, max(st_ - dec, 0), dr]
        left = 0
        for (c, lab, col), v in zip(cols, segs):
            ax.barh(j, v - 0.4, left=left, height=0.6, color=col or COLOR[m], ec=EDGE if col is None else "none", lw=0.4, zorder=3)
            left += v
        ax.text(left + 1.2, j, f"{left:.0f} s", va="center", fontsize=6.5, color=INK)
    method_axis(ax)
    ax.set_xlim(0, 100)
    ax.set_xlabel("mean seconds per instruction, runs that reached the goal")
    ax.set_title("From the sentence to arrival", loc="left", fontsize=7.5)
    h = [mpl.patches.Patch(fc=cols[0][2], label=cols[0][1]), mpl.patches.Patch(fc=cols[1][2], label=cols[1][1]),
         mpl.patches.Patch(fc="white", ec=EDGE, lw=0.5, label="Drive (method colour)")]
    ax.legend(handles=h, loc="upper center", ncol=3, frameon=False, bbox_to_anchor=(0.5, -0.2))
    style(ax)
    ax = axs[1]
    k = "Real-time factor of the drive"
    for j, m in enumerate(METHODS):
        dot(ax, j, m, pooled[(m, k)], sc=1)
    method_axis(ax, labels=False)
    ax.set_xlim(0.98, 1.02)
    ax.axvline(1.0, color=MUTED, lw=0.6)
    ax.set_xlabel("simulated time / wall time")
    ax.set_title("Real-time factor", loc="left", fontsize=7.5)
    style(ax)
    letter(axs[0], "(a)"); letter(axs[1], "(b)")
    fig.tight_layout()
    save(fig, "fig_13_real_time")


for f in (fig_rates, fig_paired, fig_heat, fig_env, fig_class, fig_cost, fig_nav, fig_time, fig_clear, fig_nav2, fig_outcomes, fig_obstacles, fig_realtime):
    f()

# outcome table
oc_tab = pd.crosstab(df["method"], df["outcome"], normalize="index").mul(100).round(2)
oc_tab.to_csv(HERE / "table_outcomes.csv")
print("done:", len(est_tab), "estimates,", len(paired), "paired rows")
