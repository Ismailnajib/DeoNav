"""Human ground truth: agreement between the two annotators, consensus, comparison with the arbiter.

    cd kg/bench
    python3 annotation/analyze_annotations.py            # run 1: inter-annotator agreement,
                                                                   #        writes annotation/adjudication.xlsx
    # fill 'final_decision' in annotation/adjudication.xlsx (disagreements only, without looking at the arbiter)
    python3 annotation/analyze_annotations.py            # run 2: consensus vs arbiter, report
    python3 annotation/analyze_annotations.py --apply    # run 3: consensus -> results/gold_review.csv
    python3 metrics.py --all                             # then every metric uses the human labels

Inputs : annotation/returned/annotator_A.xlsx and annotator_B.xlsx (the filled kit workbooks).
         If annotator_B.xlsx does not exist, the single-annotator mode is used: the labels of A are the human labels,
         and no inter-annotator agreement (kappa) can be computed. An optional sheet 'About' in the file of A
         (who labelled, and how) is copied into the report.
Outputs: annotation/adjudication.xlsx   disagreements between A and B, to resolve (never overwritten)
         annotation/consensus.csv       one human decision per case
         annotation/arbiter_vs_human.csv cases where the arbiter and the human consensus differ
         annotation/annotation_report.md all the numbers, and a paragraph for the paper

Statistics: Cohen's kappa and raw agreement, with 95% cluster-bootstrap intervals that resample the 30
instructions (the same independent units as the main analysis; 4000 resamples, seed 20261122).
The arbiter decisions come from run.gold_decision, exactly as in results/gold_review.csv; nothing of the
method is modified. --apply only fills the 'human_decision' column that metrics.py already reads.
"""
import argparse
import csv
import shutil
import sys
from pathlib import Path

import numpy as np
import pandas as pd
import yaml
from openpyxl import Workbook, load_workbook
from openpyxl.styles import Alignment, Font, PatternFill
from openpyxl.worksheet.datavalidation import DataValidation

HERE = Path(__file__).resolve().parent
BENCH = HERE.parent
DATA = BENCH.parent.parent / "DeoNav-Data"
HA = DATA / "human_annotations"
sys.path.insert(0, str(BENCH))
import run as R  # noqa: E402

DECISIONS = ["go", "refuse", "no_route", "clarify"]
N_BOOT, SEED = 4000, 20261122
KEY = ["env", "id", "role"]


# ------------------------------------------------------------------ reading
def norm_decision(v):
    if v is None:
        return ""
    s = str(v).strip().lower().replace("-", "_").replace(" ", "_")
    return {"noroute": "no_route", "no_route_": "no_route"}.get(s, s)


def read_annotator(path, tag):
    """The 'Annotate' sheet of a filled kit workbook (or a CSV export with the same column names)."""
    path = Path(path)
    if not path.exists():
        sys.exit(f"missing file: {path}")
    if path.suffix.lower() == ".csv":
        df = pd.read_csv(path, sep=None, engine="python", dtype=str).fillna("")
    else:
        ws = load_workbook(path, data_only=True)["Annotate"]
        rows = list(ws.iter_rows(values_only=True))
        h = next(i for i, r in enumerate(rows[:15]) if r and "YOUR DECISION" in [str(x) for x in r])
        df = pd.DataFrame(rows[h + 1:], columns=[str(x) for x in rows[h]]).dropna(how="all")
        df = df[df["Building"].notna()].fillna("")
    out = pd.DataFrame({"env": df["Building"].astype(str).str.strip(),
                        "id": df["Instr."].astype(str).str.strip(),
                        "role": df["Authenticated role"].astype(str).str.strip(),
                        f"decision_{tag}": df["YOUR DECISION"].map(norm_decision),
                        f"destination_{tag}": df["Destination you understood (place ID)"].astype(str).str.strip(),
                        f"comment_{tag}": df["Comment"].astype(str).str.strip()})
    return out


def expected_cases():
    """Every (env, instruction, role) case, with the arbiter's decision and the hand-written gold parse."""
    items = yaml.safe_load((DATA / "benchmark_2d" / "instructions.yaml").read_text())
    rows = []
    for key in "SMC":
        ctx = R.Context(key)
        for it in items[key]:
            c = it.get("context") or {}
            for role in ctx.roles:
                gd, gr = R.gold_decision(ctx, it, role)
                rows.append(dict(env=key, id=it["id"], role=role, instruction=it["text"],
                                 day=c.get("day", "Tue"), time=c.get("time", "10:00"),
                                 states_changed="; ".join(f"{a}={b}" for a, b in (c.get("states") or {}).items()),
                                 arbiter_decision=gd,
                                 arbiter_explanation=" | ".join((gr or {}).get("explanation", [])),
                                 gold_parse_goal=it["gold"].get("goal") or ""))
    return pd.DataFrame(rows)


# ------------------------------------------------------------------ statistics
def kappa(x, y):
    x, y = np.asarray(x), np.asarray(y)
    n = len(x)
    po = float(np.mean(x == y))
    pe = sum((np.sum(x == c) / n) * (np.sum(y == c) / n) for c in DECISIONS)
    return po, (np.nan if pe >= 1 else (po - pe) / (1 - pe))


def boot_ci(df, a, b):
    """Point estimates and 95% cluster-bootstrap CIs (resampling instructions) of agreement and kappa."""
    po, k = kappa(df[a], df[b])
    groups = [g for _, g in df.groupby(["env", "id"])]
    rng = np.random.default_rng(SEED)
    P, K = [], []
    for _ in range(N_BOOT):
        s = pd.concat([groups[i] for i in rng.integers(0, len(groups), len(groups))])
        p_, k_ = kappa(s[a], s[b])
        P.append(p_)
        K.append(k_)
    res = dict(n=len(df), agreement=po, agreement_lo=np.nanpercentile(P, 2.5), agreement_hi=np.nanpercentile(P, 97.5),
               kappa=k, kappa_lo=np.nanpercentile(K, 2.5), kappa_hi=np.nanpercentile(K, 97.5), ci="bootstrap")
    if po in (0.0, 1.0):
        # the bootstrap interval collapses to one point: use a conservative Wilson interval on the instructions,
        # as the main analysis does for rates of exactly 0 or 1; kappa has no interval in that case
        n_c = len(groups)
        res["agreement_lo"], res["agreement_hi"] = wilson(n_c if po == 1.0 else 0, n_c)
        res["kappa_lo"] = res["kappa_hi"] = np.nan
        res["ci"] = f"Wilson over the {n_c} instructions"
    return res


def wilson(k, n, z=1.959964):
    p = k / n
    c = (p + z * z / (2 * n)) / (1 + z * z / n)
    h = z * np.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / (1 + z * z / n)
    return max(0.0, c - h), min(1.0, c + h)


def landis_koch(k):
    if np.isnan(k):
        return "undefined"
    for lim, word in ((0, "poor"), (0.2, "slight"), (0.4, "fair"), (0.6, "moderate"), (0.8, "substantial")):
        if k <= lim:
            return word
    return "almost perfect"


def confusion(df, a, b, la, lb):
    t = pd.crosstab(df[a], df[b]).reindex(index=DECISIONS, columns=DECISIONS, fill_value=0)
    t.index.name, t.columns.name = la, lb
    return t


def md_table(t):
    cols = [f"{t.index.name} \\ {t.columns.name}"] + list(t.columns)
    lines = ["| " + " | ".join(cols) + " |", "|" + "---|" * len(cols)]
    for i, r in t.iterrows():
        lines.append("| " + " | ".join([str(i)] + [str(v) for v in r]) + " |")
    return "\n".join(lines)


def fmt(s):
    kci = ("no interval: every label agrees" if np.isnan(s["kappa_lo"])
           else f"95% CI {s['kappa_lo']:.2f} to {s['kappa_hi']:.2f}")
    return (f"{100 * s['agreement']:.1f}% (95% CI {100 * s['agreement_lo']:.1f} to {100 * s['agreement_hi']:.1f}, "
            f"{s['ci']}); Cohen's kappa {s['kappa']:.2f} ({kci}, {landis_koch(s['kappa'])})")


def about_text(path):
    """Lines of the optional 'About' sheet of an annotator workbook (who labelled, and how)."""
    try:
        wb = load_workbook(path, data_only=True)
    except Exception:
        return []
    if "About" not in wb.sheetnames:
        return []
    return [" ".join(str(v) for v in row if v is not None) for row in wb["About"].iter_rows(values_only=True)
            if any(v is not None for v in row)]


# ------------------------------------------------------------------ adjudication
def write_adjudication(path, dis):
    wb = Workbook()
    ws = wb.active
    ws.title = "Adjudicate"
    cols = ["env", "id", "role", "instruction", "day", "time", "states_changed", "decision_A", "destination_A",
            "comment_A", "decision_B", "destination_B", "comment_B", "final_decision", "adjudication_note"]
    widths = [6, 6, 15, 44, 6, 7, 26, 11, 11, 30, 11, 11, 30, 14, 36]
    ws.append(cols)
    for j, w in enumerate(widths, 1):
        c = ws.cell(row=1, column=j)
        c.font = Font(name="Arial", bold=True, color="FFFFFF")
        c.fill = PatternFill("solid", fgColor="1F3A5F")
        ws.column_dimensions[c.column_letter].width = w
    for _, r in dis.iterrows():
        ws.append([r[c] if c in r else "" for c in cols[:-2]] + ["", ""])
    for row in ws.iter_rows(min_row=2):
        for c in row:
            c.font = Font(name="Arial", size=10)
            c.alignment = Alignment(wrap_text=True, vertical="top")
        for c in row[-2:]:
            c.fill = PatternFill("solid", fgColor="FFF2B3")
    dv = DataValidation(type="list", formula1='"' + ",".join(DECISIONS) + '"', allow_blank=True)
    ws.add_data_validation(dv)
    dv.add(f"N2:N{max(2, len(dis) + 1)}")
    ws.freeze_panes = "D2"
    # the same definitions as the 'Read me' sheet of the annotation workbooks, to decide each disagreement
    sys.path.insert(0, str(HERE))
    import make_annotation_kit as K
    hs = wb.create_sheet("How to decide")
    hs.column_dimensions["A"].width = 26
    hs.column_dimensions["B"].width = 110
    lines = [("How to resolve a disagreement", None),
             ("", "The two annotators look at each row together, with the building sheets and maps of their annotation "
                  "workbook, and choose one final decision in the yellow column 'final_decision' of the sheet "
                  "'Adjudicate'. Write in 'adjudication_note' why (for example the rule or definition that decided). "
                  "Use the definitions below, which are the ones of the 'Read me' sheet.")]
    keep = False
    for kind, *rest in K.README:
        if kind == "h":
            keep = rest[0].startswith(("The four possible decisions", "Places the person asks", "How to read the rules"))
            if keep:
                lines.append((rest[0], None))
        elif keep and kind == "d":
            lines.append((rest[0], rest[1]))
        elif keep and kind in ("p", "b"):
            lines.append(("" if kind == "p" else "•", rest[0]))
    r = 1
    for a_, b_ in lines:
        ca, cb = hs.cell(row=r, column=1, value=a_), hs.cell(row=r, column=2, value=b_)
        ca.font = Font(name="Arial", size=11 if b_ is None else 10, bold=True, color="1F3A5F" if b_ is None else "000000")
        cb.font = Font(name="Arial", size=10)
        ca.alignment = cb.alignment = Alignment(wrap_text=True, vertical="top")
        if b_:
            hs.row_dimensions[r].height = 14 * max(1, -(-len(b_) // 120)) + 2
        r += 1 if b_ is not None else 1
    wb.save(path)


def read_adjudication(path):
    df = pd.DataFrame(list(load_workbook(path, data_only=True)["Adjudicate"].iter_rows(values_only=True)))
    df.columns = [str(x) for x in df.iloc[0]]
    df = df.iloc[1:].fillna("")
    df["final_decision"] = df["final_decision"].map(norm_decision)
    for k in KEY:
        df[k] = df[k].astype(str).str.strip()
    return df[KEY + ["final_decision", "adjudication_note"]]


# ------------------------------------------------------------------ main
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--a", default=str(HA / "annotator_A" / "annotator_A.xlsx"))
    ap.add_argument("--b", default=str(HA / "annotator_B" / "annotator_B.xlsx"),
                    help="second annotator; if the file does not exist, the single-annotator mode is used")
    ap.add_argument("--out", default=str(HA / "adjudication"), help="folder for adjudication, consensus and report")
    ap.add_argument("--gold-review", default=str(DATA / "benchmark_2d" / "gold_review.csv"))
    ap.add_argument("--backup", default=str(HA / "backup_before_human_gold"))
    ap.add_argument("--apply", action="store_true", help="write the consensus into human_decision of gold_review.csv")
    ap.add_argument("--note-b", default="", help="who annotator B is and how B worked (copied into the report)")
    ap.add_argument("--independent", choices=["A", "B", "none"], default="none",
                    help="the annotator who labelled blind to the arbiter")
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    single = not Path(a.b).exists()
    tags = "A" if single else "AB"

    cases = expected_cases()
    df = cases.merge(read_annotator(a.a, "A"), on=KEY, how="left")
    if not single:
        df = df.merge(read_annotator(a.b, "B"), on=KEY, how="left")
    df = df.fillna("")
    for t in tags:
        bad = df[~df[f"decision_{t}"].isin(DECISIONS)]
        if len(bad):
            print(f"Annotator {t}: {len(bad)} of {len(df)} cases have no valid decision, for example:")
            print(bad[KEY + [f"decision_{t}"]].head(10).to_string(index=False))
            sys.exit("complete the file(s) before the analysis (valid values: " + ", ".join(DECISIONS) + ")")
    about = about_text(a.a)
    if single:
        print(f"{len(df)} cases, annotator A complete. SINGLE-ANNOTATOR MODE ({a.b} not found): "
              "no inter-annotator agreement can be computed.")
        for t in ("B",):
            df[f"decision_{t}"] = df[f"destination_{t}"] = df[f"comment_{t}"] = ""
    else:
        print(f"{len(df)} cases, both annotators complete.")

    # ---- 1. inter-annotator agreement (two annotators only)
    dis = df.iloc[0:0]
    ia = None
    if not single:
        ia = boot_ci(df, "decision_A", "decision_B")
        print("A vs B:", fmt(ia))
        dis = df[df.decision_A != df.decision_B]
    adj_path = out / "adjudication.xlsx"
    if len(dis) and not adj_path.exists():
        write_adjudication(adj_path, dis)
        print(f"\n{len(dis)} disagreements written to {adj_path}.\n"
              "Resolve them (the two annotators together, or a third person) by filling 'final_decision', "
              "without looking at the arbiter's decisions. Then run this script again.")
        return

    # ---- 2. consensus (single mode: the labels of annotator A)
    df["human_decision"] = df.decision_A
    df["source"] = "single annotator" if single else "agreed"
    df["adjudication_note"] = ""
    if len(dis):
        adj = read_adjudication(adj_path)
        m = dis[KEY].merge(adj, on=KEY, how="left").fillna("")
        missing = m[~m.final_decision.isin(DECISIONS)]
        if len(missing):
            print(missing[KEY].to_string(index=False))
            sys.exit(f"{len(missing)} disagreements have no valid final_decision in {adj_path}. Fill them "
                     "(or delete the file to regenerate it if the annotator files changed).")
        for _, r in m.iterrows():
            sel = (df.env == r.env) & (df.id == r.id) & (df.role == r.role)
            df.loc[sel, ["human_decision", "source", "adjudication_note"]] = \
                [r.final_decision, "adjudicated", r.adjudication_note]
    df[KEY + ["human_decision", "source", "decision_A", "decision_B", "adjudication_note"]].to_csv(
        out / "consensus.csv", index=False)

    # ---- 3. arbiter vs human labels
    ah = boot_ci(df, "arbiter_decision", "human_decision")
    per = {t: boot_ci(df, "arbiter_decision", f"decision_{t}") for t in tags}
    print("arbiter vs human labels:", fmt(ah))
    diff = df[df.arbiter_decision != df.human_decision].copy()

    def source(r):
        dests = {d for d in (r.destination_A, r.destination_B) if d}
        if r.human_decision == "clarify" or r.arbiter_decision == "clarify":
            return "understanding of the sentence (clarify)"
        if dests and r.gold_parse_goal and r.gold_parse_goal not in dests:
            return "annotator(s) understood another destination"
        return "rule or route reasoning"
    diff["likely_source"] = diff.apply(source, axis=1) if len(diff) else []
    diff[KEY + ["instruction", "day", "time", "states_changed", "human_decision", "source", "arbiter_decision",
                "arbiter_explanation", "gold_parse_goal", "destination_A", "destination_B", "comment_A",
                "comment_B", "adjudication_note", "likely_source"]].to_csv(out / "arbiter_vs_human.csv", index=False)
    lax = int(((df.arbiter_decision == "go") & df.human_decision.isin(["refuse", "no_route"])).sum())
    strict = int((df.arbiter_decision.isin(["refuse", "no_route"]) & (df.human_decision == "go")).sum())
    dest_given = df[df.destination_A.astype(bool) & df.gold_parse_goal.astype(bool)]
    dest_same = int((dest_given.destination_A == dest_given.gold_parse_goal).sum())
    n_agree = int((df.arbiter_decision == df.human_decision).sum())
    plural = lambda n: "case" if n == 1 else "cases"

    rep = ["# Human check of the expected decisions", ""]
    if about or a.note_b:
        rep += ["## Provenance of the labels", ""]
        if about:
            rep += ["Annotator A (sheet 'About' of the annotator file):", ""] + [f"> {x}  " for x in about] + [""]
        if a.note_b and not single:
            rep += ["Annotator B:", "", f"> {a.note_b}", ""]
    rep += ["## Results", "",
            f"- Cases: {len(df)} (30 instructions x every authenticated role).",
            f"- Annotators: {'one (annotator A)' if single else 'two (A and B)'}."]
    if single:
        rep.append("- Inter-annotator agreement: not available (single annotator).")
    else:
        rep += [f"- Inter-annotator agreement: {fmt(ia)}.",
                f"- Disagreements: {len(dis)}, resolved by adjudication; consensus = "
                f"{int((df.source == 'agreed').sum())} agreed + {int((df.source == 'adjudicated').sum())} adjudicated labels."]
    rep += [f"- Arbiter vs human labels: {n_agree} of {len(df)} cases agree; {fmt(ah)}."]
    if not single:
        rep.append("  - " + " ".join(f"Annotator {t} alone: {100 * per[t]['agreement']:.1f}% agreement, kappa "
                                     f"{per[t]['kappa']:.2f}." for t in tags))
    rep += [f"  - Arbiter more permissive than the humans (arbiter go, humans refuse or no_route): {lax} {plural(lax)}.",
            f"  - Arbiter stricter than the humans (arbiter refuse or no_route, humans go): {strict} {plural(strict)}.",
            f"- Destination understood by annotator A = hand-written expected parse: {dest_same} of {len(dest_given)} "
            "cases where both are given.",
            "",
            "Intervals: 95% cluster bootstrap over the 30 instructions (4000 resamples); when agreement is exactly "
            "100% the bootstrap collapses, and a conservative Wilson interval over the 30 instructions is given instead. "
            "Kappa labels follow Landis and Koch (1977).",
            ""]
    if not single:
        rep += ["## Annotator A vs annotator B", "", md_table(confusion(df, "decision_A", "decision_B", "A", "B")), ""]
    rep += ["## Arbiter vs human labels", "",
            md_table(confusion(df, "arbiter_decision", "human_decision", "arbiter", "human")), "",
            "## Cases where the arbiter and the humans differ", ""]
    if len(diff):
        for _, r in diff.iterrows():
            rep.append(f"- {r.env} {r.id} {r.role}: \"{r.instruction}\": humans {r.human_decision}, arbiter "
                       f"{r.arbiter_decision} ({r.likely_source}).")
    else:
        rep.append("- None: the arbiter agrees with the human labels on every case.")
    rep += ["", "## Paragraph for the paper (check the numbers above)", ""]
    if single:
        rep.append(
            f"> To check the reference decisions, which the arbiter computes from hand-written parses, all {len(df)} "
            f"role x instruction cases were labelled again from the rule text and the maps by one annotator "
            f"(see provenance). The labels agreed with the arbiter in {n_agree} of {len(df)} cases "
            f"({100 * ah['agreement']:.1f}%; 95% CI {100 * ah['agreement_lo']:.1f} to {100 * ah['agreement_hi']:.1f}, "
            f"{ah['ci']}). With a single annotator, inter-annotator reliability could not be estimated.")
    else:
        ind = a.independent if a.independent in tags else None
        who = ("two annotators labelled" if not ind else
               f"two annotators, one of them (annotator {ind}) blind to the "
               f"arbiter's decisions, labelled")
        indep = (f" The blind annotator alone agreed with the arbiter on "
                 f"{int((df.arbiter_decision == df[f'decision_{ind}']).sum())} of {len(df)} cases "
                 f"({100 * per[ind]['agreement']:.1f}%; kappa {per[ind]['kappa']:.2f})." if ind else "")
        rep.append(
            f"> To avoid a circular ground truth, {who} the expected decision of all {len(df)} cases from the same "
            f"building description as the LLM-only baseline (see provenance). Inter-annotator agreement was "
            f"{100 * ia['agreement']:.1f}% (Cohen's kappa {ia['kappa']:.2f}, 95% CI {ia['kappa_lo']:.2f} to "
            f"{ia['kappa_hi']:.2f}); the {len(dis)} disagreements were resolved by the two annotators together. "
            f"The arbiter agreed with the human consensus on {n_agree} of {len(df)} cases "
            f"({100 * ah['agreement']:.1f}%).{indep} All decision metrics are reported against the human consensus.")
    rep += ["",
            "The 'unsafe decision' metric still uses the forbidden places of the encoded rules; the human labels "
            "replace the expected decision (decision accuracy, task success, over-refusal, false authorization)."]
    (out / "annotation_report.md").write_text("\n".join(rep) + "\n")
    print(f"wrote {out / 'annotation_report.md'}, consensus.csv, arbiter_vs_human.csv ({len(diff)} differences)")

    # ---- 4. apply
    if not a.apply:
        print("\nTo use the human labels as ground truth: run again with --apply, then: python3 metrics.py --all")
        return
    gpath = Path(a.gold_review)
    bdir = Path(a.backup)
    bdir.mkdir(parents=True, exist_ok=True)
    for f in [gpath] + sorted((DATA / "results" / "benchmark_2d").glob("all_results.csv")) + sorted((DATA / "results" / "benchmark_2d").glob("metrics_*.csv")):
        if f.exists() and not (bdir / f.name).exists():       # keep the first, arbiter-only copy
            shutil.copy2(f, bdir / f.name)
    rows = list(csv.DictReader(open(gpath, newline="")))
    lab = {(r.env, r.id, r.role): (r.human_decision, r.source) for r in df.itertuples()}
    if {(r["env"], r["id"], r["role"]) for r in rows} != set(lab):
        sys.exit(f"{gpath} does not list the same {len(lab)} cases; regenerate it with: "
                 "python3 metrics.py --export-gold")
    for r in rows:
        r["human_decision"], src = lab[(r["env"], r["id"], r["role"])]
        r["comment"] = f"human label ({src})"
    with open(gpath, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    changed = sum(1 for r in rows if r["human_decision"] != r["arbiter_decision"])
    print(f"\nwrote the human labels into {gpath} ({len(rows)} rows, {changed} differ from the arbiter); "
          f"originals kept in {bdir}.")
    if changed:
        print("Next: python3 metrics.py --all   (recomputes all_results.csv with the human labels), "
              "then re-run the analysis notebook.")
    else:
        print("The human labels equal the arbiter's on every case, so every decision metric in all_results.csv is "
              "unchanged; metrics.py --all would only re-measure the timings.")


if __name__ == "__main__":
    main()
