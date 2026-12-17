"""Fault injection: which errors in the rules or the map are stopped before the robot uses them? (offline, no API call)

Every error class below was fixed before the first run. Each class is applied at EVERY place of the three buildings
where it can occur, one error per faulty copy (no sampling, no random choice). The project folder is only read: each
faulty copy is built in a temporary directory with the unmodified project code.

Layers, in the order of the pipeline:
  build      reference checks of build_kg.py (clean message: KGError) or a Python exception ("crash")
  shacl      SHACL validation of the graph (shapes.ttl, as in build_kg.py)
  scenarios  the regression scenarios of the building (run_scenarios.py), only for copies that pass build and SHACL
Two further measurements:
  shacl_alone  SHACL when the reference checks of build_kg.py are switched off
  effect       for copies that pass build and SHACL: do the decisions (hard-forbidden elements after the evacuation
               step of query.py, obligations, evacuation) differ from the original in at least one context of a grid:
               every role x every window boundary and midpoint x Tue/Thu/Sat x default states, one non-default state,
               or the fire alarm with one other non-default state

Version note: the first full run compared the arbiter's raw output, before the evacuation step (in which only safety
rules stay in force), and never combined the fire alarm with another state. It therefore could not see any effect of
swapping safety and regulation (class W6: 0 changes). The effect measure was corrected after that run; the error
classes and the other layers are unchanged. The outputs of the first run are kept as fault_injection_*_v1.csv.

    python3 fault_injection.py --kg PATH_TO_kg [--jobs 16] [--limit N]
Writes fault_injection_cases.csv and fault_injection_summary.csv next to this script.
"""
import argparse
import copy
import csv
import json
import shutil
import subprocess
import sys
import tempfile
from collections import OrderedDict, defaultdict
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
ONTOUT = HERE.parents[1] / "DeoNav-Data" / "results" / "experiments" / "ontology"
CODE_FILES = ["arbiter_kg.lp", "build_kg.py", "kg_to_asp.py", "query.py", "run_scenarios.py"]   # copied to <tmp>/kg
DATA_FILES = [("knowledge/ontology", "deonav.ttl"), ("knowledge/ontology", "shapes.ttl"),
              ("benchmark_2d", "scenarios.yaml")]                  # copied to <tmp>/DeoNav-Data

# ---------------------------------------------------------------- runner executed inside each temporary copy
RUNNER = r'''
import json, sys
key, mode = sys.argv[1], sys.argv[2]
import build_kg
out = dict(build="ok", shacl=None, msg="")
if mode == "nochecks":
    build_kg.check_refs = lambda *a, **k: None
try:
    g, ttl, lp, st = build_kg.build(key)
except build_kg.KGError as e:
    out.update(build="stopped", msg=str(e).replace("\n", " ")[:200])
except Exception as e:
    out.update(build="crash", msg=f"{type(e).__name__}: {e}"[:200])
if out["build"] == "ok":
    try:
        ok, text = build_kg.validate_shacl(g)
        out["shacl"] = "pass" if ok else "stopped"
        if not ok:
            msgs = [l.strip() for l in text.splitlines() if l.strip().startswith("Message:")]
            out["msg"] = (msgs[0] if msgs else text[:160])[:200]
    except Exception as e:
        out.update(shacl="crash", msg=f"{type(e).__name__}: {e}"[:200])
print("RESULT" + json.dumps(out))
'''

PROBE = r'''
import itertools, json, re, sys
from pathlib import Path
import clingo
key, base_facts = sys.argv[1], Path(sys.argv[2]).read_text()
import yaml
from query import World
w = World(key); mut = w.facts
Y = yaml.safe_load(Path(f"../DeoNav-Data/knowledge/rules/rules_{key}.yaml").read_text()); B = yaml.safe_load(Path(sys.argv[3]).read_text())
pts = {0, 600}
for R in (Y, B):
    for n in R["norms"]:
        for x in (n.get("during") or []) + (n.get("except") or []):
            for t in (x["from"], x["to"]):
                h, m = map(int, str(t).split(":")); pts.add((h * 60 + m) % 1440)
p = sorted(pts); mids = [(a + b) // 2 for a, b in zip(p, p[1:] + [1440])]
times = sorted(set(p + mids))
one = [{v: str(x)} for v, d in B["states"].items() for x in d["values"] if str(x) != str(d["default"])]
# the fire alarm is also combined with every other non-default state: an evacuation keeps safety rules only
states = [{}] + one + [{**a, "fire_alarm": "on"} for a in one if "fire_alarm" not in a]
LEVEL = {}
def level(facts):
    if id(facts) not in LEVEL:
        LEVEL[id(facts)] = {m.group(1): int(m.group(2)) for m in re.finditer(r'level\("([^"]+)",(\d)\)', facts)}
    return LEVEL[id(facts)]
def sig(facts, role, t, day, st):
    w.facts = facts
    r = w.arbitrate(role, f"{t // 60:02d}:{t % 60:02d}", day, st, [])
    forb = r["forbidden"]
    if r["evacuate"]:                    # same step as World.query(): only safety rules stay in force
        forb = {e: ns for e, ns in forb.items() if any(level(facts).get(n) == 3 for n in ns)}
    return (frozenset(forb), frozenset((a, v, e) for a, v, el in r["obliged"].values() for e in el), bool(r["evacuate"]))
n = 0; diff = None
for st, day, role, t in itertools.product(states, ("Tue", "Thu", "Sat"), B["roles"], times):
    n += 1
    if sig(mut, role, t, day, st) != sig(base_facts, role, t, day, st):
        diff = [role, f"{t // 60:02d}:{t % 60:02d}", day, st]; break
print("RESULT" + json.dumps(dict(changed=diff is not None, contexts=n, first=diff)))
'''


def run(args, cwd, timeout=900):
    p = subprocess.run([sys.executable, *args], cwd=cwd, capture_output=True, text=True, timeout=timeout)
    for line in p.stdout.splitlines():
        if line.startswith("RESULT"):
            return json.loads(line[6:]), p
    return None, p


# ---------------------------------------------------------------- error classes
FAMILY = OrderedDict([
    ("R", "Unknown identifier in a rule"), ("V", "Missing or illegal value in a rule"),
    ("X", "Exception without effect"), ("T", "Error in the building map"),
    ("W", "Well-formed but wrong rule")])


def mutants(key, rules, topo, covers):
    """Yield (class id, family, description, site, rules, topo)."""
    N = rules["norms"]
    byid = {n["id"]: n for n in N}
    roles = list(rules["roles"])
    sp = {s["id"]: s for s in topo["spaces"]}
    circ = {"corridor", "lobby", "bridge", "aisle"}
    conns = [d["id"] for d in topo["doors"] + topo["junctions"]]

    def edit(i, f):
        r = copy.deepcopy(rules)
        f(r["norms"][i])
        return r
    linked = {n["id"] for n in N if n.get("overrides")} | {o for n in N for o in n.get("overrides", [])}

    def out(cls, desc, site, r=None, t=None):
        return cls, cls[0], desc, f"{key}:{site}", r or rules, t or topo

    def win(n):
        return "during" if n.get("during") else "except" if n.get("except") else None

    for i, n in enumerate(N):
        nid, tg = n["id"], n["target"]
        for cls, fld, bad in (("R1", "spaces", "X-99"), ("R2", "connections", "J-X-Y"), ("R3", "zones", "NoZone"),
                              ("R4", "room_types", "NoType")):
            if fld in tg:
                yield out(cls, f"unknown {fld[:-1].replace('_', ' ')}", nid,
                          edit(i, lambda m, fld=fld, bad=bad: m["target"][fld].__setitem__(0, bad)))
        if n.get("roles"):
            yield out("R5", "unknown role", nid, edit(i, lambda m: m["roles"].__setitem__(0, "Guest")))
        if n.get("when"):
            def f(m):
                v = next(iter(m["when"])); m["when"]["no_state"] = m["when"].pop(v)
            yield out("R6", "unknown state variable", nid, edit(i, f))

            def f2(m):
                m["when"][next(iter(m["when"]))] = "no_value"
            yield out("V6", "state value that is not allowed", nid, edit(i, f2))
        if n.get("overrides"):
            yield out("R7", "exception to an unknown rule", nid,
                      edit(i, lambda m: m["overrides"].__setitem__(0, "X-N99")))
        w = win(n)
        if w and n[w][0].get("days"):
            yield out("R8", "unknown day", nid, edit(i, lambda m, w=w: m[w][0]["days"].__setitem__(0, "Xyz")))
        yield out("V1", "unknown rule type", nid, edit(i, lambda m: m.__setitem__("type", "ban")))
        yield out("V2", "unknown authority", nid, edit(i, lambda m: m.__setitem__("authority", "policy")))
        if i:
            yield out("V3", "duplicate rule identifier", nid,
                      edit(i, lambda m, p=N[i - 1]["id"]: m.__setitem__("id", p)))
        if n["type"] == "obligation":
            yield out("V4", "obligation without an action", nid, edit(i, lambda m: m.pop("action")))
        else:
            yield out("V5", "action on a prohibition or permission", nid,
                      edit(i, lambda m: m.__setitem__("action", "announce")))
        if n.get("action") == "speed_limit":
            yield out("V7", "speed limit without a value", nid, edit(i, lambda m: m.pop("value")))
            yield out("V8", "negative speed limit", nid, edit(i, lambda m: m.__setitem__("value", -0.3)))
        yield out("V9", "missing rule text", nid, edit(i, lambda m: m.pop("text")))
        if w:
            yield out("V10", "impossible time (25:00)", nid,
                      edit(i, lambda m, w=w: m[w][0].__setitem__("from", "25:00")))
            yield out("V11", "time window of zero length", nid,
                      edit(i, lambda m, w=w: m[w][0].__setitem__("to", m[w][0]["from"])))
        for o in n.get("overrides", []):
            j = next(a for a, b in enumerate(N) if b["id"] == o)
            yield out("X1", "exception to a rule of higher authority", f"{nid}>{o}",
                      edit(j, lambda m: m.__setitem__("authority", "safety")))
            fld = "spaces" if "spaces" in tg else "connections"
            pool = sorted(sp) if fld == "spaces" else sorted(conns)
            other = next(e for e in pool if e not in covers[o])
            yield out("X2", "exception and rule share no place", f"{nid}>{o}",
                      edit(i, lambda m, fld=fld, other=other: m.__setitem__("target", {fld: [other]})))
            flip = {"prohibition": "permission", "permission": "prohibition"}
            yield out("X3", "exception of the same type as its rule", f"{nid}>{o}",
                      edit(i, lambda m: m.__setitem__("type", flip[m["type"]])))
            yield out("X4", "two rules declared exceptions to each other", f"{nid}>{o}",
                      edit(j, lambda m, nid=nid: m.__setitem__("overrides", m.get("overrides", []) + [nid])))
        # ---- well formed but wrong
        if n.get("overrides"):
            yield out("W1", "forgotten exception", nid, edit(i, lambda m: m.pop("overrides")))
        if n.get("roles"):
            alt = next((r for r in roles if r not in n["roles"]), None)
            if alt:
                yield out("W2", "wrong role", nid, edit(i, lambda m, alt=alt: m["roles"].__setitem__(0, alt)))
        if "spaces" in tg:
            s0 = tg["spaces"][0]
            same = sorted(s for s in sp if (sp[s]["kind"] in circ) == (sp[s0]["kind"] in circ))
            k0 = same.index(s0)
            alt = next(s for s in same[k0 + 1:] + same[:k0] if s not in tg["spaces"])
            yield out("W3", "wrong place", nid, edit(i, lambda m, alt=alt: m["target"]["spaces"].__setitem__(0, alt)))
        if w:
            def f3(m, w=w):
                for t in ("from", "to"):
                    h, mi = map(int, str(m[w][0][t]).split(":"))
                    m[w][0][t] = f"{(h + 2) % 24:02d}:{mi:02d}"
            yield out("W4", "time window shifted by two hours", nid, edit(i, f3))
        if n["type"] != "obligation" and nid not in linked:
            flip = {"prohibition": "permission", "permission": "prohibition"}
            yield out("W5", "prohibition and permission swapped", nid,
                      edit(i, lambda m: m.__setitem__("type", flip[m["type"]])))
        swap = {"safety": "regulation", "regulation": "safety"}
        yield out("W6", "safety and regulation swapped", nid,
                  edit(i, lambda m: m.__setitem__("authority", swap[m["authority"]])))
    for v in rules["states"]:
        r = copy.deepcopy(rules); r["states"][v]["default"] = "no_value"
        yield out("V12", "default state that is not allowed", v, r)
    for r0, d in rules["roles"].items():
        if d and d.get("sub_role_of"):
            r = copy.deepcopy(rules); r["roles"][r0]["sub_role_of"] = "Guest"
            yield out("R9", "unknown parent role", r0, r)
    for s in topo["spaces"]:
        if s["kind"] in circ:
            continue
        t = copy.deepcopy(topo)
        t["doors"] = [d for d in t["doors"] if s["id"] not in d["connects"]]
        yield out("T1", "room without a door", s["id"], None, t)
    for i, d in enumerate(topo["doors"]):
        t = copy.deepcopy(topo); t["doors"][i]["connects"][1] = "X-99"
        yield out("T2", "door to an unknown space", d["id"], None, t)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--kg", default=str(HERE.parents[1] / "kg"))
    ap.add_argument("--jobs", type=int, default=16)
    ap.add_argument("--limit", type=int, default=0)
    a = ap.parse_args()
    kg = Path(a.kg)
    data = kg.parent / "DeoNav-Data"
    work = []
    sys.path.insert(0, str(kg))
    for key in "SMC":
        rules = yaml.safe_load((data / "knowledge" / "rules" / f"rules_{key}.yaml").read_text())
        topo = json.loads((data / "knowledge" / "topology" / f"env_{key}_topology.json").read_text())
        facts = (data / "knowledge" / "graphs" / f"env_{key}_facts.lp").read_text()
        import re
        covers = defaultdict(set)
        for m in re.finditer(r'target\("([^"]+)","([^"]+)"\)', facts):
            covers[m.group(1)].add(m.group(2))
        work.append((key, "C0", "C", "unmodified copy (control)", f"{key}:none", rules, topo))
        ms = list(mutants(key, rules, topo, covers))
        if a.limit:
            ms = ms[:: max(1, len(ms) // a.limit)]
        work += [(key, *m) for m in ms]
    print(len(work), "faulty copies including 3 controls", flush=True)

    def one(job):
        key, cls, fam, desc, site, rules, topo = job
        row = dict(env=key, cls=cls, family=fam, error=desc, site=site)
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            d = root / "kg"; dd = root / "DeoNav-Data"
            for sub in ("kg", "DeoNav-Data/knowledge/ontology", "DeoNav-Data/knowledge/rules", "DeoNav-Data/knowledge/topology",
                        "DeoNav-Data/knowledge/graphs", "DeoNav-Data/benchmark_2d", "DeoNav-Data/results/benchmark_2d"):
                (root / sub).mkdir(parents=True, exist_ok=True)
            for f in CODE_FILES:
                shutil.copy(kg / f, d / f)
            for sub, f in DATA_FILES:
                shutil.copy(data / sub / f, dd / sub / f)
            (dd / "knowledge" / "rules" / f"rules_{key}.yaml").write_text(yaml.safe_dump(rules, sort_keys=False, allow_unicode=True))
            (dd / "knowledge" / "topology" / f"env_{key}_topology.json").write_text(json.dumps(topo))
            (d / "runner.py").write_text(RUNNER); (d / "probe.py").write_text(PROBE)
            alone, p = run(["runner.py", key, "nochecks"], d)
            row["shacl_alone"] = "error" if alone is None else (alone["shacl"] or "build_" + alone["build"])
            r, p = run(["runner.py", key, "normal"], d)
            if r is None:
                row.update(build="runner_error", msg=p.stderr[-200:])
                return row
            row.update(build=r["build"], shacl=r["shacl"] or "", msg=r["msg"])
            if r["build"] == "ok" and r["shacl"] == "pass":
                s = subprocess.run([sys.executable, "run_scenarios.py", key], cwd=d, capture_output=True, text=True)
                row["scenarios"] = "pass" if s.returncode == 0 else \
                    ("stopped" if "scenarios pass" in s.stdout else "crash")
                e, p = run(["probe.py", key, str(data / "knowledge" / "graphs" / f"env_{key}_facts.lp"),
                            str(data / "knowledge" / "rules" / f"rules_{key}.yaml")], d, timeout=3600)
                row["effect"] = "error" if e is None else ("changed" if e["changed"] else "none")
                row["contexts"] = "" if e is None else e["contexts"]
        return row

    rows = []
    with ThreadPoolExecutor(a.jobs) as ex:
        for i, row in enumerate(ex.map(one, work), 1):
            rows.append(row)
            if i % 100 == 0:
                print(i, "/", len(work), flush=True)
    cols = ["env", "cls", "family", "error", "site", "build", "shacl", "shacl_alone", "scenarios", "effect",
            "contexts", "msg"]
    with open(ONTOUT / "fault_injection_cases.csv", "w", newline="") as f:
        w = csv.DictWriter(f, cols); w.writeheader()
        for r in rows:
            w.writerow({c: r.get(c, "") for c in cols})
    agg = OrderedDict()
    for r in sorted(rows, key=lambda r: (r["cls"][0], int(r["cls"][1:]))):
        s = agg.setdefault(r["cls"], dict(cls=r["cls"], family=FAMILY.get(r["family"], "Control"), error=r["error"],
                                          injected=0, build_stopped=0, build_crash=0, shacl_stopped=0, passed=0,
                                          shacl_alone_stopped=0, passed_changed=0, scenarios_stopped=0,
                                          scenarios_stopped_changed=0, other=0))
        s["injected"] += 1
        if r["build"] == "stopped": s["build_stopped"] += 1
        elif r["build"] == "crash": s["build_crash"] += 1
        elif r.get("shacl") == "stopped": s["shacl_stopped"] += 1
        elif r.get("shacl") == "pass":
            s["passed"] += 1
            ch, sc = r.get("effect") == "changed", r.get("scenarios") != "pass"
            s["passed_changed"] += ch; s["scenarios_stopped"] += sc; s["scenarios_stopped_changed"] += ch and sc
        else: s["other"] += 1
        s["shacl_alone_stopped"] += r.get("shacl_alone") == "stopped"
    with open(ONTOUT / "fault_injection_summary.csv", "w", newline="") as f:
        w = csv.DictWriter(f, list(next(iter(agg.values())))); w.writeheader(); w.writerows(agg.values())
    for s in agg.values():
        print(s)


if __name__ == "__main__":
    main()
