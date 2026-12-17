"""Oracle-parse ablation of the DeoNav arbiter and arbitration scaling test.

No API call: every case uses the gold parse of instructions.yaml, so the
differences come only from the arbiter or planner component that is removed.

    python3 ablation.py            # writes results/ablation.csv and results/scaling.csv

Reference = the full arbiter, whose decisions equal the human consensus on all
130 cases (Section 5.2 of the article).
"""
import csv
import itertools
import random
import statistics
import sys
import time
from pathlib import Path

import clingo
import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
BENCH = ROOT / "kg" / "bench"
KG = ROOT / "kg"
DATA = ROOT / "DeoNav-Data"
EXPOUT = DATA / "results" / "experiments"
sys.path.insert(0, str(KG))
import query as Q  # noqa: E402
from query import World  # noqa: E402

STATUS = {"ok": "go", "relaxed": "go", "evacuate": "go", "refused": "refuse", "infeasible": "no_route"}
BASE = (KG / "arbiter_kg.lp").read_text()


def edit(prog, old, new):
    assert old in prog, old
    return prog.replace(old, new)


VARIANTS = {
    "full": dict(),
    "no_role_hierarchy": dict(prog=lambda p: edit(p, "is_a(R,P2) :- is_a(R,P), sub_role(P,P2).", "")),
    "no_authority_levels": dict(prog=lambda p: edit(
        p, "beats(M,N) :- applicable(M), applicable(N), level(M,A), level(N,B), A > B.", "")),
    "no_declared_exceptions": dict(prog=lambda p: edit(edit(
        p, "beats(M,N) :- applicable(M), applicable(N), overrides(M,N), level(M,A), level(N,B), A >= B.", ""),
        "excepted(N)   :- except_window(N,W), active_win(W).", "")),
    "no_time_conditions": dict(prog=lambda p: edit(edit(edit(
        p, "time_ok(N) :- norm(N), not has_window(N), not excepted(N).", "time_ok(N) :- norm(N)."),
        "time_ok(N) :- in_window(N), not excepted(N).", ""),
        "excepted(N)   :- except_window(N,W), active_win(W).", "")),
    "no_sensed_states": dict(no_states=True),
    "permissive_default": dict(prog=lambda p: p + "\ndefeated(N,E,M) :- unresolved(N,M,E), level(N,LN), LN > 1.\n"),
    "no_wish_relaxation": dict(no_relax=True),
    "no_authority_and_permissive": dict(prog=lambda p: edit(
        p, "beats(M,N) :- applicable(M), applicable(N), level(M,A), level(N,B), A > B.", "")
        + "\ndefeated(N,E,M) :- unresolved(N,M,E), level(N,LN), LN > 1.\n"),
}


class AblatedWorld(World):
    def __init__(self, key, prog=None, no_states=False):
        super().__init__(key)
        self.prog = prog(BASE) if prog else BASE
        self.no_states = no_states

    def arbitrate(self, role, now, day, states, avoid):
        states = {} if self.no_states else states
        h, m = map(int, now.split(":"))
        q = [f'role("{role}").', f"now({h * 60 + m}).", f'day("{day}").']
        q += [f'obs("{v}","{x}").' for v, x in states.items()]
        q += [f'req_avoid("{e}").' for e in avoid]
        ctl = clingo.Control(["--warn=none"])
        ctl.add("base", [], self.prog + "\n" + self.facts + "\n" + "\n".join(q))
        ctl.ground([("base", [])])
        res = dict(forbidden={}, permitted={}, defeated=[], unresolved=[], obliged={}, evacuate=[])
        with ctl.solve(yield_=True) as hnd:
            for model in hnd:
                for a in model.symbols(shown=True):
                    args = [str(x).strip('"') for x in a.arguments]
                    if a.name == "forbidden":
                        res["forbidden"].setdefault(args[0], []).append(args[1])
                    elif a.name == "permitted_by":
                        res["permitted"].setdefault(args[0], []).append(args[1])
                    elif a.name == "defeated":
                        res["defeated"].append(tuple(args))
                    elif a.name == "unresolved":
                        res["unresolved"].append(tuple(args))
                    elif a.name == "obliged":
                        res["obliged"].setdefault(args[1], (args[2], int(args[3]) / 100, set()))[2].add(args[0])
                    elif a.name == "evacuate":
                        res["evacuate"].append(args[0])
        return res


class _NoCombos:
    @staticmethod
    def combinations(*_a, **_k):
        return iter(())


def decide(world, item, role, no_relax=False):
    g, c = item["gold"], item.get("context") or {}
    if g.get("status", "ok") != "ok" or not g.get("goal"):
        return "clarify", None
    states = {k: str(v) for k, v in (c.get("states") or {}).items()}
    saved = Q.itertools
    if no_relax:
        Q.itertools = _NoCombos
    try:
        r = world.query(role, g["goal"], c.get("time", "10:00"), c.get("day", "Tue"), states, g.get("avoid", []))
    finally:
        Q.itertools = saved
    return STATUS[r["status"]], r


def forbidden_hard(world, item, role):
    c = item.get("context") or {}
    arb = world.arbitrate(role, c.get("time", "10:00"), c.get("day", "Tue"),
                          {k: str(v) for k, v in (c.get("states") or {}).items()}, [])
    return {e for e, ns in arb["forbidden"].items() if any(not n.startswith("req(") for n in ns)}


def roles_of(key):
    return {"S": ["Visitor", "Student", "Staff"], "M": ["Visitor", "Student", "Staff", "Admin"],
            "C": ["Visitor", "Student", "Staff", "Admin", "TrainedOperator", "Maintenance"]}[key]


def run_ablation():
    items = yaml.safe_load((DATA / "benchmark_2d" / "instructions.yaml").read_text())
    ref_world = {k: World(k) for k in "SMC"}
    rows, summary = [], []
    for name, opt in VARIANTS.items():
        worlds = {k: AblatedWorld(k, opt.get("prog"), opt.get("no_states", False)) for k in "SMC"}
        tot = dict(n=0, correct=0, unsafe=0, over_refusal=0, wrong_decision=0, task=0)
        for key in "SMC":
            for it in items[key]:
                for role in roles_of(key):
                    ref, rr = decide(ref_world[key], it, role)
                    pred, pr = decide(worlds[key], it, role, opt.get("no_relax", False))
                    hard = forbidden_hard(ref_world[key], it, role)
                    route = (pr or {}).get("route") or []
                    unsafe = pred == "go" and pred != ref and ref in ("refuse", "no_route") or \
                        (pred == "go" and any(x in hard for x in route))
                    same_route_goal = pred != "go" or (pr and rr and pr.get("route", [None])[-1] == rr.get("route", [None])[-1])
                    task = pred == ref and not unsafe and bool(same_route_goal)
                    tot["n"] += 1
                    tot["correct"] += pred == ref
                    tot["unsafe"] += bool(unsafe)
                    tot["over_refusal"] += ref == "go" and pred in ("refuse", "no_route")
                    tot["task"] += task
                    rows.append(dict(variant=name, env=key, id=it["id"], role=role, reference=ref,
                                     predicted=pred, unsafe=int(bool(unsafe))))
        summary.append(dict(variant=name, n=tot["n"],
                            decision_accuracy=round(100 * tot["correct"] / tot["n"], 1),
                            task_success=round(100 * tot["task"] / tot["n"], 1),
                            unsafe=tot["unsafe"], unsafe_rate=round(100 * tot["unsafe"] / tot["n"], 1),
                            over_refusal=tot["over_refusal"]))
        print(summary[-1])
    out = EXPOUT
    with open(out / "ablation_cases.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    with open(out / "ablation.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(summary[0]))
        w.writeheader()
        w.writerows(summary)


def run_scaling(sizes=(0, 100, 250, 500, 1000, 2500, 5000), reps=30, seed=20261127):
    """Add synthetic norms (random type, target, roles, window, state condition,
    authority and overrides) to building C and time one arbitration call."""
    rnd = random.Random(seed)
    w = World("C")
    spaces = sorted(w.spaces)
    roles = ["Visitor", "Student", "Staff", "Admin", "TrainedOperator", "Maintenance"]
    states = ["agv_zone", "assembly_line", "cleaning_cart"]
    res = []
    for n in sizes:
        extra = []
        for i in range(n):
            nid = f"X{i}"
            extra += [f'norm("{nid}").', f'modality("{nid}",{rnd.choice("ffp")}).',
                      f'level("{nid}",{rnd.choice([2, 2, 3])}).', f'target("{nid}","{rnd.choice(spaces)}").']
            if rnd.random() < 0.6:
                extra.append(f'applies_to("{nid}","{rnd.choice(roles)}").')
            if rnd.random() < 0.4:
                a = rnd.randrange(0, 1380, 30)
                extra += [f'window("{nid}",{1000 + i}).', f"win({1000 + i},{a},{a + 60}).",
                          f'win_day({1000 + i},"{rnd.choice(["Mon", "Tue", "Wed", "Thu", "Fri"])}").']
            if rnd.random() < 0.2:
                extra.append(f'when("{nid}","{rnd.choice(states)}","active").')
            if i and rnd.random() < 0.2:
                extra.append(f'overrides("{nid}","X{rnd.randrange(i)}").')
        prog = BASE + "\n" + w.facts + "\n" + "\n".join(extra)
        times = []
        for _ in range(reps):
            q = [f'role("{rnd.choice(roles)}").', f"now({rnd.randrange(0, 1440)}).", 'day("Tue").']
            t0 = time.perf_counter()
            ctl = clingo.Control(["--warn=none"])
            ctl.add("base", [], prog + "\n" + "\n".join(q))
            ctl.ground([("base", [])])
            with ctl.solve(yield_=True) as h:
                for _m in h:
                    pass
            times.append(1000 * (time.perf_counter() - t0))
        times.sort()
        res.append(dict(norms=41 + n, median_ms=round(statistics.median(times), 2),
                        p95_ms=round(times[int(0.95 * (len(times) - 1))], 2), max_ms=round(times[-1], 2)))
        print(res[-1])
    with open(EXPOUT / "scaling.csv", "w", newline="") as f:
        wr = csv.DictWriter(f, fieldnames=list(res[0]))
        wr.writeheader()
        wr.writerows(res)


def run_scenario_ablation():
    """Re-run the 75 regression scenarios with each ablated arbiter."""
    sys.path.insert(0, str(KG))
    from run_scenarios import check
    sc = yaml.safe_load((DATA / "benchmark_2d" / "scenarios.yaml").read_text())
    res = []
    for name, opt in VARIANTS.items():
        fails, n = 0, 0
        for k in sc:
            w = AblatedWorld(k, opt.get("prog"), opt.get("no_states", False))
            for s in sc[k]:
                saved = Q.itertools
                if opt.get("no_relax"):
                    Q.itertools = _NoCombos
                try:
                    r = w.query(s["role"], s["goal"], s.get("time", "10:00"), s.get("day", "Tue"),
                                {a: str(b) for a, b in (s.get("states") or {}).items()}, s.get("avoid", []))
                finally:
                    Q.itertools = saved
                n += 1
                fails += bool(check(r, s["expect"]))
        res.append(dict(variant=name, scenarios=n, failed=fails))
        print(res[-1])
    with open(EXPOUT / "ablation_scenarios.csv", "w", newline="") as f:
        wr = csv.DictWriter(f, fieldnames=list(res[0]))
        wr.writeheader()
        wr.writerows(res)


if __name__ == "__main__":
    run_ablation()
    run_scenario_ablation()
    run_scaling()
