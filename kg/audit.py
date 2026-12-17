"""Independent audit of the DeoNav arbiter and planner.

    python3 audit.py            # S, M, C, 1500 random situations each

Checks
 A. Arbiter semantics: a small Python re-implementation of the norm semantics (roles with sub-roles,
    time windows incl. midnight, days, states, safety > regulation > request, declared exceptions,
    cautious default) must give exactly the same forbidden set as clingo.
 B. Routes: every route returned starts at the entrance, ends at the goal, is connected, never uses a
    forbidden place or connection, only crosses rooms that allow transit, respects every kept "avoid",
    and is as short as an independent Dijkstra (networkx) on the permitted graph.
 C. Decisions: "refused" only when the goal itself is forbidden; "infeasible" only when no permitted route
    exists even after dropping every avoid wish; "relaxed" drops a minimum number of wishes.
"""
import itertools
import random
import re
import sys
from pathlib import Path

import networkx as nx
import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import build_kg as BK  # noqa: E402
from query import World  # noqa: E402

DAYS = ["Mon", "Tue", "Wed", "Thu", "Fri", "Sat", "Sun"]
LEVEL = {"safety": 3, "regulation": 2}


def mins(h):
    a, b = map(int, h.split(":"))
    return 60 * a + b


class Reference:
    def __init__(self, key):
        topo, rules = BK.load(key)
        self.rules = rules
        spaces, conns, zones = {}, {}, {}
        CIRC = BK.CIRCULATION
        for s in topo["spaces"]:
            kind = s["kind"]
            access = "restricted" if kind == "restricted" else "public" if kind in ("public", "lobby") else "normal"
            spaces[s["id"]] = dict(kind=kind, access=access, room_type=s.get("room_type") or BK.room_type(s["name"], kind))
        for d in topo["doors"] + topo["junctions"]:
            conns[d["id"]] = d
        for z, zd in (rules.get("zones") or {}).items():
            zones[z] = [s for s in spaces if re.match(zd["pattern"], s)]
        allel = list(spaces) + list(conns)
        self.cov = {n["id"]: BK.resolve_target(n["target"], spaces, conns, zones, allel) for n in rules["norms"]}
        self.parent = {r: (v or {}).get("sub_role_of") for r, v in rules["roles"].items()}

    def isa(self, role, r0):
        while role:
            if role == r0:
                return True
            role = self.parent.get(role)
        return False

    @staticmethod
    def in_win(w, t, day):
        a, b = mins(w["from"]), mins(w["to"])
        if w.get("days") and a < b and day not in w["days"]:
            return False
        if a < b:
            return a <= t < b
        if w.get("days") and day not in w["days"]:
            return False
        return t >= a or t < b

    def forbidden(self, role, now, day, states, avoid):
        t = mins(now)
        st = {v: str(d["default"]) for v, d in (self.rules.get("states") or {}).items()}
        st.update(states)
        norms = []
        for n in self.rules["norms"]:
            if n.get("roles") and not any(self.isa(role, r) for r in n["roles"]):
                continue
            if n.get("during") and not any(self.in_win(w, t, day) for w in n["during"]):
                continue
            if any(self.in_win(w, t, day) for w in n.get("except") or []):
                continue
            if any(st.get(v) != str(x) for v, x in (n.get("when") or {}).items()):
                continue
            norms.append((n["id"], n["type"], LEVEL[n["authority"]], set(n.get("overrides", [])), self.cov[n["id"]]))
        for e in avoid:
            norms.append((f"req({e})", "prohibition", 1, set(), {e}))
        out = {}
        for nid, typ, lvl, _, cov in norms:
            if typ != "prohibition":
                continue
            for e in cov:
                beaten = False
                if lvl == 1:                # requester wishes cannot be lifted by a permission
                    out.setdefault(e, set()).add(nid)
                    continue
                for mid, mtyp, mlvl, movr, mcov in norms:
                    if mtyp == "permission" and e in mcov and (mlvl > lvl or (nid in movr and mlvl >= lvl)):
                        beaten = True
                        break
                if not beaten:
                    out.setdefault(e, set()).add(nid)
        return out


def graph(w, blocked, goal, start):
    """Independent door graph (networkx): START -> doors of the start space, door -> door inside a
    crossable space, door -> GOAL when the door opens on the goal. Weights = straight-line distances."""
    import math
    G = nx.Graph()
    d = lambda p, q: math.hypot(p[0] - q[0], p[1] - q[1])
    p0 = w.entrance_xy if start == w.entrance else w.xy[start]
    by_space = {}
    for c, (a, b) in w.conn_spaces.items():
        if c in blocked:
            continue
        by_space.setdefault(a, []).append(c)
        by_space.setdefault(b, []).append(c)
    G.add_node("START"); G.add_node("GOAL")
    for c in by_space.get(start, []):
        G.add_edge("START", c, weight=d(p0, w.xy[c]))
    for z, cs in by_space.items():
        if z in blocked and z != start:
            continue
        if z == goal:
            for c in cs:
                G.add_edge(c, "GOAL", weight=d(w.xy[c], w.xy[goal]))
            continue
        if z not in w.transit:
            continue
        for i, a in enumerate(cs):
            for b in cs[i + 1:]:
                G.add_edge(a, b, weight=d(w.xy[a], w.xy[b]))
    return G


def audit(key, n_cases, seed=7):
    rnd = random.Random(seed)
    w = World(key)
    ref = Reference(key)
    rules = w.rules
    roles = list(rules["roles"])
    states = rules.get("states") or {}
    times = sorted({"00:30", "06:30", "07:30", "08:45", "09:30", "10:05", "10:30", "11:45", "12:30", "13:15",
                    "14:05", "15:30", "16:30", "18:30", "19:30", "20:30", "22:30", "23:30"})
    corridors = [s for s in w.spaces if s not in ref.cov and w.names[s] and s in w.transit]
    rooms = [s for s in w.spaces if s not in w.transit]
    errors, stats = [], {}
    for i in range(n_cases):
        role, now, day = rnd.choice(roles), rnd.choice(times), rnd.choice(DAYS)
        st = {v: str(rnd.choice(d["values"])) for v, d in states.items() if rnd.random() < 0.35}
        st = {v: x for v, x in st.items() if not (v == "fire_alarm" and x == "on" and rnd.random() < 0.8)}
        goal = rnd.choice(rooms if rnd.random() < 0.85 else list(w.spaces))
        avoid = rnd.sample([c for c in corridors if c != goal], k=min(len(corridors) - 1, rnd.choice([0, 0, 1, 1, 2])))
        eff_avoid = [x for x in avoid if x != w.entrance]       # the robot cannot avoid where it stands
        # A. semantics
        arb = w.arbitrate(role, now, day, st, eff_avoid)
        clingo_f = {e: {x.replace('"', "") for x in v} for e, v in arb["forbidden"].items()}
        py_f = ref.forbidden(role, now, day, st, eff_avoid)
        if clingo_f != py_f:
            diff = {e for e in set(clingo_f) | set(py_f) if clingo_f.get(e) != py_f.get(e)}
            errors.append(f"[A] {role} {day} {now} {st} avoid={avoid}: differs on {sorted(diff)[:5]}")
            continue
        res = w.query(role, goal, now, day, st, avoid)
        stats[res["status"]] = stats.get(res["status"], 0) + 1
        hard = {e for e, ns in py_f.items() if any(not n.startswith("req(") for n in ns)}
        start = w.entrance
        if res["status"] == "evacuate":
            continue
        if res["status"] == "refused":
            if goal not in hard:
                errors.append(f"[C] refused but goal {goal} not hard-forbidden ({role} {now})")
            continue
        if goal in hard:
            errors.append(f"[C] goal {goal} forbidden but status {res['status']}")
            continue
        if res["status"] == "infeasible":
            G = graph(w, hard, goal, start)
            if nx.has_path(G, "START", "GOAL"):
                errors.append(f"[C] infeasible but a permitted route exists to {goal} ({role} {day} {now} {st})")
            continue
        route = res["route"]
        kept = set(avoid) - set(res.get("explanation") and [d for d in avoid if f"'avoid {d}" in " ".join(res["explanation"]) or d in " ".join(e for e in res["explanation"] if "relaxation" in e)] or [])
        dropped = set()
        for line in res["explanation"]:
            m = re.search(r"drop 'avoid (.*)'", line)
            if m:
                dropped = {x.strip() for x in m.group(1).split(",")}
        kept = set(eff_avoid) - dropped
        # B. route checks
        if route[0] != start or route[-1] != goal:
            errors.append(f"[B] route ends wrong {route[:2]}..{route[-2:]}")
        for a, b in zip(route, route[1:]):
            if not any(m == b for m, _ in w.adj.get(a, [])):
                errors.append(f"[B] {a}-{b} not linked")
        for j, x in enumerate(route):
            if x in hard:
                errors.append(f"[B] route uses forbidden {x} ({role} {day} {now} {st})")
            if x in kept:
                errors.append(f"[B] route uses avoided {x}")
            if x in w.spaces and 0 < j < len(route) - 1 and x not in w.transit:
                errors.append(f"[B] route crosses room {x}")
        G = graph(w, hard | kept, goal, start)
        best = 0.0 if goal == start else nx.dijkstra_path_length(G, "START", "GOAL", weight="weight")
        if abs(best - res["length_m"]) > 0.15:
            errors.append(f"[B] not shortest: {res['length_m']} vs {best:.1f} ({goal})")
        # C. minimal relaxation
        if res["status"] == "relaxed":
            for k in range(len(dropped)):
                for sub in itertools.combinations(eff_avoid, k):
                    Gk = graph(w, hard | (set(eff_avoid) - set(sub)), goal, start)
                    if nx.has_path(Gk, "START", "GOAL"):
                        errors.append(f"[C] relaxation not minimal: {sorted(dropped)} but {sub} suffices")
        elif res["status"] == "ok" and dropped:
            errors.append("[C] ok with dropped wishes")
    return stats, errors


if __name__ == "__main__":
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 1500
    total = 0
    for k in "SMC":
        stats, errs = audit(k, n)
        total += len(errs)
        print(f"{k}: {n} random situations  {stats}  errors: {len(errs)}")
        for e in errs[:8]:
            print("   ", e)
    print("ALL CHECKS PASSED" if total == 0 else f"{total} problems found")
