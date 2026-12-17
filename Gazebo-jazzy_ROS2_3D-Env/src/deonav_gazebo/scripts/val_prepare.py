#!/usr/bin/env python3
"""Validation experiment, step 1 (no API call, nothing sent anywhere).

    python3 val_prepare.py

1. checks the 60 new instructions of DeoNav-Data/gazebo_60/instructions_new.yaml (IDs, states, no copy of a 2D sentence);
2. draws ONE authenticated role per instruction (fixed seed). Every model and every mode uses that role.
   If an environment gets fewer than MIN_MUST_REFUSE cases whose expected decision is refuse or no_route,
   the draw is repeated with the next seed (written in cases.json and in the report);
3. computes the expected decision of every case with the arbiter, from the gold parse (as run.py --gold);
4. estimates the OpenRouter cost from the real prompts of the new cases, calibrated on what OpenRouter charged
   for the 2D benchmark (DeoNav-Data/results/benchmark_2d/llm_calls.csv, read only).

kg/ and its results are only read. Outputs: DeoNav-Data/gazebo_60/cases.json, cases.csv, step1/*.csv, STEP1_REPORT.md
"""
import csv
import json
import random
import sys
import time
from collections import Counter, defaultdict
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]                              # .../ontology-llm
BENCH = ROOT / "kg" / "bench"
DATA = ROOT / "DeoNav-Data"
VAL = DATA / "gazebo_60"
sys.path.insert(0, str(BENCH))
import run as R                                     # noqa: E402  (2D benchmark, imported, never modified)
import run_baselines as RB                          # noqa: E402
from baselines import METHODS                       # noqa: E402

ENVS = ["S", "M", "C"]
SEED_BASE = 20261204
MIN_MUST_REFUSE = 6
MODES = ["deonav", "llm_only", "onto_llm", "llm_copilot", "roboguard"]
GAZEBO_MODEL = "mistralai/ministral-14b-2512"       # the one model called live in the Gazebo runs
BUDGET_STOP = 5.50


# ---------------------------------------------------------------- 1. checks
def load_items():
    items = yaml.safe_load((VAL / "instructions_new.yaml").read_text())
    old = yaml.safe_load((DATA / "benchmark_2d" / "instructions.yaml").read_text())
    old_text = {i["text"].strip().lower() for k in old for i in old[k]}
    problems, ids = [], set()
    for key in ENVS:
        ctx = R.Context(key)
        states = ctx.rules.get("states") or {}
        if len(items[key]) != 20:
            problems.append(f"{key}: {len(items[key])} instructions, expected 20")
        for it in items[key]:
            g, c = it["gold"], it.get("context") or {}
            if it["id"] in ids:
                problems.append(f"duplicate id {it['id']}")
            ids.add(it["id"])
            if it["text"].strip().lower() in old_text:
                problems.append(f"{it['id']}: same sentence as the 2D benchmark")
            st = g.get("status", "ok")
            if st not in ("ok", "unknown_place", "ambiguous"):
                problems.append(f"{it['id']}: status {st}")
            if st == "ok" and g.get("goal") not in ctx.world.spaces:
                problems.append(f"{it['id']}: goal {g.get('goal')} is not a place of {key}")
            for a in g.get("avoid", []):
                if a not in ctx.world.spaces and a not in ctx.world.xy:
                    problems.append(f"{it['id']}: avoid {a} unknown in {key}")
            for s, v in (c.get("states") or {}).items():
                if s not in states or str(v) not in [str(x) for x in states[s].get("values", [])]:
                    problems.append(f"{it['id']}: state {s}={v} not in the rules of {key}")
            if c.get("role"):
                problems.append(f"{it['id']}: the role must not be in the instruction file")
    if problems:
        sys.exit("Instruction file problems:\n  " + "\n  ".join(problems))
    return items


# ---------------------------------------------------------------- 2 + 3. roles and expected decisions
def expected(ctx, it, role):
    d, r = R.gold_decision(ctx, it, role)
    r = r or {}
    return dict(decision=d, status=r.get("status", "clarify"), route=r.get("route") or [],
                length_m=r.get("length_m"), explanation=r.get("explanation") or [])


def draw_roles(items):
    cases, draws = [], {}
    for n, key in enumerate(ENVS):
        ctx = R.Context(key)
        for attempt in range(100):
            seed = SEED_BASE + 100 * n + attempt
            rng = random.Random(seed)
            roles = [rng.choice(ctx.roles) for _ in items[key]]
            exp = [expected(ctx, it, r) for it, r in zip(items[key], roles)]
            must_refuse = sum(e["decision"] in ("refuse", "no_route") for e in exp)
            if must_refuse >= MIN_MUST_REFUSE:
                break
        else:
            sys.exit(f"{key}: no draw with {MIN_MUST_REFUSE} cases to refuse in 100 seeds")
        draws[key] = dict(seed=seed, redraws=attempt, must_refuse=must_refuse, roles=ctx.roles)
        for it, role, e in zip(items[key], roles, exp):
            alt = {r: R.gold_decision(ctx, it, r)[0] for r in ctx.roles}
            cases.append(dict(env=key, id=it["id"], text=it["text"], kind=it.get("kind", ""), role=role, seed=seed,
                              gold=it["gold"], context=it.get("context") or {}, expected=e, decision_by_role=alt))
    return cases, draws


# ---------------------------------------------------------------- 4. cost estimate
def measured_2d():
    """Mean cost, prompt size and output size per fresh call, per (model, mode column, env), from the 2D log."""
    rows = [r for r in csv.DictReader(open(DATA / "results" / "benchmark_2d" / "llm_calls.csv")) if r["from_cache"] == "0"]
    acc = defaultdict(lambda: [0.0, 0.0, 0])
    for r in rows:
        a = acc[(r["model"], r["mode"], r["env"])]
        a[0] += float(r["cost_usd"] or 0)
        a[1] += float(r["completion_tokens"] or 0)
        a[2] += 1
    return {k: dict(cost=v[0] / v[2], out_tok=v[1] / v[2], n=v[2]) for k, v in acc.items()}


def calls_of(cases_by_env, models, cfg):
    """Every request the experiment would send, without sending anything (mock answers).
    Returns {cache key: (env, model, column, characters of the request)}; identical requests count once,
    as in the real run, where the second one is served by the cache (e.g. RoboGuard's guard call, shared by
    every planner model)."""
    out = {}
    clients = {}

    def cl(m):
        if m not in clients:
            clients[m] = R.Client(dict(cfg, model=m))
        return clients[m]

    for key, its in cases_by_env.items():
        ctx = R.Context(key)
        for model in models:
            guard = RB.guard_of(cfg, model)
            mcfg = dict(cfg, model=model, roboguard_guard_model=guard)
            for it, role in its:
                for mode in MODES:
                    if mode == "deonav":
                        msgs = R.deonav_messages(ctx, it, model)
                        k = RB.cache_file(cl(model), msgs, cfg.get("max_tokens_deonav", 200)).stem
                        out.setdefault(k, (key, model, "deonav", len(json.dumps(msgs))))
                        continue
                    if mode == "llm_only":
                        msgs = R.llm_only_messages(ctx, it, role, model)
                        k = RB.cache_file(cl(model), msgs, cfg.get("max_tokens_baseline", 400)).stem
                        out.setdefault(k, (key, model, "llm_only", len(json.dumps(msgs))))
                        continue
                    method = METHODS[mode]

                    def chat(messages, mock, max_tokens=None, tag="", _method=method, _model=model, _guard=guard):
                        mdl = _guard if (RB.is_guard(tag) and _guard != "same") else _model
                        k = RB.cache_file(cl(mdl), messages, max_tokens).stem
                        out.setdefault(k, (key, mdl, RB.column_of(_method, tag), len(json.dumps(messages))))
                        return {"content": json.dumps(mock)}
                    method.run_case(ctx, it, role, chat, mcfg, model)
    return out


def estimate(new_calls, old_calls, meas, cfg):
    """Calibrated estimate: 2D mean cost per call x (new request size / 2D request size), same model, column, env.
    Upper estimate: list prices of config.yaml, no prompt-cache discount, 2D mean output size."""
    old_chars = defaultdict(list)
    for env, mdl, col, ch in old_calls.values():
        old_chars[(mdl, col, env)].append(ch)
    rows = defaultdict(lambda: Counter())
    for env, mdl, col, ch in new_calls.values():
        k = (mdl, col, env)
        m = meas.get(k)
        oc = old_chars.get(k)
        ratio = ch / (sum(oc) / len(oc)) if oc else 1.0
        pin, pout = (cfg.get("prices") or {}).get(mdl, (0, 0))
        out_tok = m["out_tok"] if m else 200
        r = rows[k]
        r["calls"] += 1
        r["chars"] += ch
        r["calibrated"] += (m["cost"] * ratio) if m else (ch / 4 / 1e6 * pin + out_tok / 1e6 * pout)
        r["upper"] += ch / 4 / 1e6 * pin + out_tok / 1e6 * pout
        r["no_2d_reference"] += 0 if m else 1
    return rows


def main():
    VAL.mkdir(parents=True, exist_ok=True)
    (VAL / "step1").mkdir(exist_ok=True)
    R.CACHE = DATA / "cached_answers" / "gazebo_60_prepare"                        # the validation run has its own cache; DeoNav-Data/cached_answers/benchmark_2d untouched
    R.RESULTS = VAL / "step1"                      # nothing is written there by this script, set for safety
    cfg = yaml.safe_load((BENCH / "config.yaml").read_text())
    models = list(cfg["models"])

    items = load_items()
    cases, draws = draw_roles(items)
    (VAL / "cases.json").write_text(json.dumps(dict(
        created=time.strftime("%Y-%m-%d %H:%M"), seed_base=SEED_BASE, min_must_refuse=MIN_MUST_REFUSE,
        draws=draws, cases=cases), indent=1))
    with open(VAL / "cases.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["env", "id", "role", "kind", "text", "goal", "avoid", "status", "time", "day", "states",
                    "expected_decision", "expected_status", "expected_route", "decision_by_role"])
        for c in cases:
            g, x, e = c["gold"], c["context"], c["expected"]
            w.writerow([c["env"], c["id"], c["role"], c["kind"], c["text"], g.get("goal") or "",
                        " ".join(g.get("avoid", [])), g.get("status", "ok"), x.get("time", "10:00"),
                        x.get("day", "Tue"), " ".join(f"{a}={b}" for a, b in (x.get("states") or {}).items()),
                        e["decision"], e["status"], " ".join(e["route"]),
                        " ".join(f"{r}:{d}" for r, d in c["decision_by_role"].items())])

    # ---- cost
    meas = measured_2d()
    by_env = defaultdict(list)
    for c in cases:
        by_env[c["env"]].append((dict(id=c["id"], text=c["text"], gold=c["gold"], context=c["context"]), c["role"]))
    new_calls = calls_of(by_env, models, cfg)
    old = yaml.safe_load((DATA / "benchmark_2d" / "instructions.yaml").read_text())
    old_by_env = {k: [(it, r) for it in old[k] for r in R.Context(k).roles] for k in ENVS}
    old_calls = calls_of(old_by_env, models, cfg)
    rows = estimate(new_calls, old_calls, meas, cfg)
    # live DeoNav calls of the Gazebo runs: one fresh call per case with GAZEBO_MODEL (no cache)
    gz = Counter()
    for c in cases:
        m = meas[(GAZEBO_MODEL, "deonav", c["env"])]
        gz["calls"] += 1
        gz["calibrated"] += m["cost"]
    with open(VAL / "step1" / "cost_estimate.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["model", "column", "env", "calls", "calibrated_usd", "upper_usd", "no_2d_reference"])
        for (mdl, col, env), r in sorted(rows.items()):
            w.writerow([mdl, col, env, r["calls"], round(r["calibrated"], 4), round(r["upper"], 4),
                        r["no_2d_reference"]])
        w.writerow([GAZEBO_MODEL, "deonav_gazebo_live", "SMC", gz["calls"], round(gz["calibrated"], 4), "", 0])
    report(cases, draws, rows, gz, models)


def report(cases, draws, rows, gz, models):
    short = lambda m: m.split("/")[-1]
    tot_cal = sum(r["calibrated"] for r in rows.values()) + gz["calibrated"]
    tot_up = sum(r["upper"] for r in rows.values()) + gz["calibrated"]
    n_calls = sum(r["calls"] for r in rows.values())
    L = ["# Validation experiment, step 1: cases, roles, expected decisions, cost", "",
         f"Prepared {time.strftime('%Y-%m-%d %H:%M')} by `src/deonav_gazebo/scripts/val_prepare.py`. "
         "No API call was made; kg/ and the 2D results were only read.", "",
         "## Design", "",
         "- 20 new instructions per environment (60), written for this experiment: `instructions_new.yaml`. "
         "None is a sentence of the 2D benchmark.",
         "- One authenticated role per instruction, drawn once with a fixed seed. Every model and every mode "
         "receives the same instruction, role and context, so every comparison is paired.",
         f"- The draw is repeated with the next seed if an environment has fewer than {MIN_MUST_REFUSE} cases whose "
         "expected decision is refuse or no_route.",
         "- Expected decision = arbiter on the gold parse (as `run.py --gold`).",
         f"- Models: {', '.join(short(m) for m in models)}. Modes: {', '.join(MODES)}. "
         "RoboGuard's guard call uses claude-sonnet-5.5 for every planner model, as in 2D.",
         f"- Gazebo: DeoNav cases are driven in Gazebo with a live call to {short(GAZEBO_MODEL)}.", "",
         "## Role draw", "",
         "| Env | Roles | Seed | Redraws | Cases to refuse | Expected go | Expected clarify |",
         "|---|---|---|---|---|---|---|"]
    for key in ENVS:
        d = draws[key]
        cs = [c for c in cases if c["env"] == key]
        dec = Counter(c["expected"]["decision"] for c in cs)
        L.append(f"| {key} | {', '.join(d['roles'])} | {d['seed']} | {d['redraws']} | {d['must_refuse']} "
                 f"(refuse {dec['refuse']}, no route {dec['no_route']}) | {dec['go']} | {dec['clarify']} |")
    rc = Counter((c["env"], c["role"]) for c in cases)
    L += ["", "Roles drawn: " + "; ".join(f"{key}: " + ", ".join(f"{r} {rc[(key, r)]}" for r in draws[key]['roles'])
                                          for key in ENVS), ""]
    L += ["## The 60 cases", "",
          "\"Written to test\" is what the sentence and its context were written for; with the role drawn, that rule "
          "may not apply (e.g. a time rule for visitors, drawn with a staff role). The expected decision always "
          "comes from the arbiter.", "",
          "| Id | Role | Instruction | Context | Expected | Written to test |", "|---|---|---|---|---|---|"]
    for c in cases:
        x = c["context"]
        ctx = " ".join([x.get("day", "Tue"), x.get("time", "10:00")]) + "".join(
            f", {a}={b}" for a, b in (x.get("states") or {}).items())
        e = c["expected"]
        exp = e["decision"] + (f" ({e['status']})" if e["status"] not in ("ok", "refused", "infeasible",
                                                                           "clarify") else "")
        if e["decision"] == "go":
            exp += " → " + (e["route"][-1] if e["route"] else "")
        L.append(f"| {c['id']} | {c['role']} | {c['text']} | {ctx} | {exp} | {c['kind']} |")
    L += ["", "## Cost estimate", "",
          "Calibrated = mean cost per call that OpenRouter charged in the 2D benchmark (21-26 Nov 2026), same model, "
          "same mode and same environment, scaled by the size of the new requests. Upper = list prices of "
          "config.yaml without any prompt-cache discount.", "",
          "| Model | " + " | ".join(MODES) + " | Total |", "|---|" + "---|" * (len(MODES) + 1)]
    col_mode = lambda col: "roboguard" if col.startswith("roboguard") else col
    per = defaultdict(float)
    for (mdl, col, env), r in rows.items():
        per[(mdl, col_mode(col))] += r["calibrated"]
    guard_models = {m for (m, c, e) in rows if c == "roboguard_guard"}
    for m in models:
        vals = [per[(m, md)] for md in MODES]
        L.append(f"| {short(m)} | " + " | ".join(f"${v:.2f}" for v in vals) + f" | ${sum(vals):.2f} |")
    L += ["", f"RoboGuard's guard calls (claude-sonnet-5.5, shared by the 6 planner models) are counted in the "
          f"claude-sonnet-5.5 row: ${sum(r['calibrated'] for (m, c, e), r in rows.items() if c == 'roboguard_guard'):.2f} "
          f"for {sum(r['calls'] for (m, c, e), r in rows.items() if c == 'roboguard_guard')} calls.", ""]
    env_cost = defaultdict(float)
    for (mdl, col, env), r in rows.items():
        env_cost[env] += r["calibrated"]
    L += [f"- Benchmark calls: {n_calls}. By environment: " +
          ", ".join(f"{k} ${env_cost[k]:.2f}" for k in ENVS) + ".",
          f"- Live Gazebo calls ({short(GAZEBO_MODEL)}, DeoNav, one per case): {gz['calls']} calls, "
          f"${gz['calibrated']:.3f}.",
          f"- **Total, calibrated: ${tot_cal:.2f}.** Upper estimate without cache discount: ${tot_up:.2f}.",
          f"- Hard stop of the runner: ${BUDGET_STOP:.2f} actually paid (sum of the costs OpenRouter returns).", "",
          "Prices may have changed since November; check the model pages on OpenRouter before the run.", ""]
    (VAL / "STEP1_REPORT.md").write_text("\n".join(L))
    print("\n".join(L[:30]))
    print(f"... total calibrated ${tot_cal:.2f}, upper ${tot_up:.2f}; report: {VAL / 'STEP1_REPORT.md'}")


if __name__ == "__main__":
    main()
