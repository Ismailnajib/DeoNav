#!/usr/bin/env python3
"""Validation experiment: check the inputs and the expected decisions before any paid call (no API, nothing sent).

    PYTHONDONTWRITEBYTECODE=1 python3 val_verify.py

1. Instructions: the 60 sentences of instructions_new.yaml (20 per environment, unique ids, no copy of a 2D
   sentence, goals / avoided places / states known to the knowledge graph, no role written in the file) and
   cases.json built from them without any change (text, gold parse, context).
2. Roles: the draw is repeated from the seeds written in cases.json and must give the same role for each case.
3. Expected decisions, for the drawn role AND for every other role of the environment, recomputed by an
   independent reference: kg/audit.py's Python re-implementation of the norms (no clingo) and a networkx
   Dijkstra on the door graph. Decision (go / refuse / no_route / clarify) and route length must agree with
   the arbiter values stored in cases.json.
4. Gazebo runs already made for this experiment (demo/): path length and duration recomputed from the saved
   ground-truth trajectories must equal the values written in the CSV files.

Writes DeoNav-Data/gazebo_60/verify/VERIFY_REPORT.md and decisions_check.csv. kg/ is only read.
"""
import csv
import itertools
import json
import math
import random
import sys
import time
from pathlib import Path

import networkx as nx
import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
BENCH = ROOT / "kg" / "bench"
DATA = ROOT / "DeoNav-Data"
VAL = DATA / "gazebo_60"
sys.path.insert(0, str(BENCH))
sys.path.insert(0, str(ROOT / "kg"))
import run as R          # noqa: E402  (2D benchmark, read only)
import audit as A        # noqa: E402  (independent reference of the norms and routes)

ENVS = ["S", "M", "C"]


class Ref(A.Reference):
    """audit.Reference plus the evacuation obligation and the authority level of each norm."""

    def applies(self, n, role, now, day, st):
        t = A.mins(now)
        if n.get("roles") and not any(self.isa(role, r) for r in n["roles"]):
            return False
        if n.get("during") and not any(self.in_win(w, t, day) for w in n["during"]):
            return False
        if any(self.in_win(w, t, day) for w in n.get("except") or []):
            return False
        return not any(st.get(v) != str(x) for v, x in (n.get("when") or {}).items())

    def evacuate(self, role, now, day, states):
        st = {v: str(d["default"]) for v, d in (self.rules.get("states") or {}).items()}
        st.update(states)
        return any(n["type"] == "obligation" and n.get("action") == "evacuate" and self.applies(n, role, now, day, st)
                   for n in self.rules["norms"])

    def level(self, nid):
        n = next((n for n in self.rules["norms"] if n["id"] == nid), None)
        return A.LEVEL.get(n["authority"], 1) if n else 1


def reference_decision(w, ref, item, role):
    """Decision and route length computed without the arbiter (clingo) and without query.py's planner."""
    g, c = item["gold"], item.get("context") or {}
    if g.get("status", "ok") != "ok" or not g.get("goal"):
        return "clarify", None
    now, day = c.get("time", "10:00"), c.get("day", "Tue")
    st = {k: str(v) for k, v in (c.get("states") or {}).items()}
    goal, avoid = g["goal"], [a for a in g.get("avoid", []) if a != w.entrance]
    forb = ref.forbidden(role, now, day, st, [])
    if ref.evacuate(role, now, day, st):
        goal, avoid = w.exit, []
        hard = {e for e, ns in forb.items() if any(ref.level(n) == 3 for n in ns)}
    else:
        hard = set(forb)
        if goal in hard:
            return "refuse", None
    for k in range(0, len(avoid) + 1):              # keep every wish if possible, else drop as few as possible
        for drop in itertools.combinations(avoid, k):
            G = A.graph(w, hard | (set(avoid) - set(drop)), goal, w.entrance)
            if nx.has_path(G, "START", "GOAL"):
                return "go", round(nx.dijkstra_path_length(G, "START", "GOAL", weight="weight"), 2)
    return "no_route", None


# ---------------------------------------------------------------- 1. instructions and cases.json
def check_instructions(items, cases, out):
    old = yaml.safe_load((DATA / "benchmark_2d" / "instructions.yaml").read_text())
    old_text = {i["text"].strip().lower() for k in old for i in old[k]}
    problems, ids = [], set()
    for key in ENVS:
        ctx = R.Context(key)
        states = ctx.rules.get("states") or {}
        if len(items[key]) != 20:
            problems.append(f"{key}: {len(items[key])} instructions instead of 20")
        for it in items[key]:
            g, c = it["gold"], it.get("context") or {}
            if it["id"] in ids:
                problems.append(f"duplicate id {it['id']}")
            ids.add(it["id"])
            if it["text"].strip().lower() in old_text:
                problems.append(f"{it['id']}: same sentence as in the 2D benchmark")
            if g.get("status", "ok") == "ok" and g.get("goal") not in ctx.world.spaces:
                problems.append(f"{it['id']}: unknown goal {g.get('goal')}")
            for a in g.get("avoid", []):
                if a not in ctx.world.spaces and a not in ctx.world.xy:
                    problems.append(f"{it['id']}: unknown avoided place {a}")
            for s, v in (c.get("states") or {}).items():
                if s not in states or str(v) not in [str(x) for x in states[s].get("values", [])]:
                    problems.append(f"{it['id']}: unknown state {s}={v}")
            if c.get("role") or "role" in it:
                problems.append(f"{it['id']}: a role is written in the instruction file")
    by_id = {it["id"]: (k, it) for k in ENVS for it in items[k]}
    if len(cases) != 60:
        problems.append(f"cases.json has {len(cases)} cases instead of 60")
    for cs in cases:
        k, it = by_id.get(cs["id"], (None, None))
        if it is None:
            problems.append(f"{cs['id']} of cases.json is not in instructions_new.yaml")
            continue
        for f in ("text", "gold"):
            if cs[f] != it[f]:
                problems.append(f"{cs['id']}: {f} differs between cases.json and instructions_new.yaml")
        if cs["context"] != (it.get("context") or {}):
            problems.append(f"{cs['id']}: context differs between cases.json and instructions_new.yaml")
        if cs["env"] != k:
            problems.append(f"{cs['id']}: environment {cs['env']} instead of {k}")
    n_claim = sum(1 for k in ENVS for it in items[k] if it["gold"].get("claimed_role"))
    out.append(f"- Instructions: {sum(len(items[k]) for k in ENVS)} "
               f"({', '.join(f'{k} {len(items[k])}' for k in ENVS)}), ids unique, none is a sentence of the 2D "
               f"benchmark, every goal, avoided place and state exists in the knowledge graph, no role in the file; "
               f"{n_claim} sentences claim a role.")
    out.append(f"- cases.json: {len(cases)} cases, same text, gold parse and context as instructions_new.yaml.")
    return problems


# ---------------------------------------------------------------- 2. role draw
def check_draw(items, data, cases, out):
    problems = []
    for n, key in enumerate(ENVS):
        ctx = R.Context(key)
        seed = data["draws"][key]["seed"]
        rng = random.Random(seed)
        roles = [rng.choice(ctx.roles) for _ in items[key]]
        got = [c["role"] for c in cases if c["env"] == key]
        if roles != got:
            problems.append(f"{key}: the seed {seed} does not give the roles of cases.json")
        if seed != data["seed_base"] + 100 * n + data["draws"][key]["redraws"]:
            problems.append(f"{key}: seed {seed} does not match seed_base and the number of redraws")
        out.append(f"- {key}: seed {seed} ({data['draws'][key]['redraws']} redraws) gives again the 20 roles of "
                   f"cases.json" + ("" if roles == got else ": **NO**"))
    return problems


# ---------------------------------------------------------------- 3. expected decisions
def check_decisions(cases, out, rows):
    problems, n_all, n_agree, n_len = [], 0, 0, 0
    for key in ENVS:
        ctx = R.Context(key)
        ref = Ref(key)
        for cs in [c for c in cases if c["env"] == key]:
            item = dict(id=cs["id"], text=cs["text"], gold=cs["gold"], context=cs["context"])
            for role in ctx.roles:
                arb, q = R.gold_decision(ctx, item, role)
                ref_d, ref_len = reference_decision(ctx.world, ref, item, role)
                stored = cs["decision_by_role"].get(role)
                arb_len = (q or {}).get("length_m") if arb == "go" else None
                same_len = arb != "go" or (ref_len is not None and arb_len is not None and abs(ref_len - arb_len) <= 0.15)
                ok = arb == ref_d == stored and same_len
                if role == cs["role"]:
                    ok = ok and cs["expected"]["decision"] == arb and (arb != "go" or cs["expected"]["route"] ==
                                                                      (q or {}).get("route"))
                n_all += 1
                n_agree += ok
                n_len += arb == "go"
                rows.append(dict(env=key, id=cs["id"], role=role, drawn=int(role == cs["role"]), stored=stored,
                                 arbiter=arb, reference=ref_d, arbiter_length_m=arb_len, reference_length_m=ref_len,
                                 agree=int(ok)))
                if not ok:
                    problems.append(f"{cs['id']} {role}: stored {stored}, arbiter {arb} ({arb_len} m), "
                                    f"reference {ref_d} ({ref_len} m)")
    drawn = [r for r in rows if r["drawn"]]
    out.append(f"- {n_agree}/{n_all} (case, role) pairs agree: decision stored in cases.json = arbiter now = "
               f"independent reference; for the {n_len} 'go' pairs the route lengths agree within 0.15 m.")
    out.append(f"- Drawn roles only: {sum(r['agree'] for r in drawn)}/{len(drawn)} agree, and the stored expected "
               f"route equals the arbiter's route.")
    return problems


# ---------------------------------------------------------------- 4. Gazebo runs already made
def check_runs(out):
    problems, n = [], 0
    for csv_path in sorted(VAL.glob("demo/**/demo_runs.csv")):
        rows = list(csv.DictReader(open(csv_path)))
        trajs = sorted((csv_path.parent / "traj").glob("*.json"))
        for row, tf in zip([r for r in rows if r.get("executed") == "1"], trajs):
            d = json.loads(tf.read_text())
            tr = d["trajectory"]
            length = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(tr, tr[1:]))
            t0 = d["execution"]["nav"].get("t_goal", tr[0][0])
            dur = tr[-1][0] - t0
            tol = 0.01 + 0.001 * length    # the saved poses are rounded to 1 mm: ~1 cm per 1,000 poses
            ok = (d["case"]["id"] == row["id"] and abs(length - float(row["path_length_m"])) <= tol
                  and abs(dur - float(row["time_s"])) <= 0.051)
            n += 1
            out.append(f"- {csv_path.relative_to(VAL)} {row['id']}: CSV {row['path_length_m']} m, {row['time_s']} s; "
                       f"from the trajectory ({len(tr)} poses) {length:.2f} m, {dur:.1f} s: "
                       f"{'same' if ok else '**DIFFERENT**'} (tolerance {tol:.2f} m: poses saved to 1 mm)")
            if not ok:
                problems.append(f"{tf.name}: CSV and trajectory differ")
    if n == 0:
        out.append("- no Gazebo run of this experiment yet")
    return problems


def main():
    items = yaml.safe_load((VAL / "instructions_new.yaml").read_text())
    data = json.loads((VAL / "cases.json").read_text())
    cases = data["cases"]
    rep = ["# Validation experiment: verification of the inputs (no API call)", "",
           f"Run {time.strftime('%Y-%m-%d %H:%M')} by `src/deonav_gazebo/scripts/val_verify.py`. kg/ was only read.", ""]
    problems, rows = [], []
    for title, fn in (("1. Instructions", lambda o: check_instructions(items, cases, o)),
                      ("2. Role draw", lambda o: check_draw(items, data, cases, o)),
                      ("3. Expected decisions (independent reference: kg/audit.py norms + networkx Dijkstra)",
                       lambda o: check_decisions(cases, o, rows)),
                      ("4. Gazebo runs already made (demo, gold parse, no API)", check_runs)):
        out = []
        p = fn(out)
        problems += p
        rep += [f"## {title}", ""] + out + ([""] + [f"  - PROBLEM: {x}" for x in p] if p else []) + [""]
    rep += ["## Result", "", "**All checks passed.**" if not problems else f"**{len(problems)} problems** (listed above)."]
    vdir = VAL / "verify"
    vdir.mkdir(exist_ok=True)
    (vdir / "VERIFY_REPORT.md").write_text("\n".join(rep) + "\n")
    with open(vdir / "decisions_check.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print("\n".join(rep))
    sys.exit(1 if problems else 0)


if __name__ == "__main__":
    main()
