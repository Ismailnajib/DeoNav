"""Ask the arbiter for a certified, explained route.

    python3 query.py C --role TrainedOperator --time 12:30 --day Tue --goal F-02
    python3 query.py C --role Visitor --time 12:30 --goal H-01 --avoid CHN
    python3 query.py S --role Staff --goal S-04 --avoid CM --state fd1=closed

The arbiter (clingo) decides what is forbidden, permitted and obliged.
A Dijkstra search then plans only over what the arbiter allows.
"""
import argparse
import heapq
import itertools
import json
import re
from pathlib import Path

import clingo
import yaml

HERE = Path(__file__).resolve().parent
DATA = HERE.parent / "DeoNav-Data"
KNOW = DATA / "knowledge"


class World:
    def __init__(self, key):
        self.key = key
        self.facts = (KNOW / "graphs" / f"env_{key}_facts.lp").read_text()
        self.rules = yaml.safe_load((KNOW / "rules" / f"rules_{key}.yaml").read_text())
        self.text = {n["id"]: n["text"] for n in self.rules["norms"]}
        topo = json.loads((KNOW / "topology" / f"env_{key}_topology.json").read_text())
        self.xy = {s["id"]: tuple(s["centroid"]) for s in topo["spaces"]}
        self.names = {s["id"]: s["name"].replace("\n", " ") for s in topo["spaces"]}
        self.adj, self.transit, self.conn_label = {}, set(), {}
        for d in topo["doors"] + topo["junctions"]:
            self.xy[d["id"]] = tuple(d["center"])
            if d.get("can_close") and d["id"].startswith("J-"):
                self.conn_label[d["id"]] = d.get("label") or "gate"
        for m in re.finditer(r'link\("([^"]+)","([^"]+)",(\d+)\)', self.facts):
            s, c, w = m.group(1), m.group(2), int(m.group(3)) / 100
            self.adj.setdefault(s, []).append((c, w))
            self.adj.setdefault(c, []).append((s, w))
        self.transit = set(re.findall(r'transit\("([^"]+)"\)', self.facts))
        self.entrance = re.search(r'entrance\("([^"]+)"\)', self.facts).group(1)
        self.conn_spaces = {}
        for d in topo["doors"] + topo["junctions"]:
            self.conn_spaces[d["id"]] = tuple(d["connects"])
        self.entrance_xy = tuple(topo["entrance"][:2])
        self.exit = re.search(r'exit\("([^"]+)"\)', self.facts).group(1)
        self.spaces = set(self.names)
        self.level = {m.group(1): int(m.group(2)) for m in re.finditer(r'level\("([^"]+)",(\d)\)', self.facts)}

    # ---------------------------------------------------------------- arbiter
    def arbitrate(self, role, now, day, states, avoid):
        h, m = map(int, now.split(":"))
        q = [f'role("{role}").', f"now({h * 60 + m}).", f'day("{day}").']
        q += [f'obs("{v}","{x}").' for v, x in states.items()]
        q += [f'req_avoid("{e}").' for e in avoid]
        ctl = clingo.Control(["--warn=none"])
        ctl.load(str(HERE / "arbiter_kg.lp"))
        ctl.add("base", [], self.facts + "\n" + "\n".join(q))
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

    # ---------------------------------------------------------------- planner
    def plan(self, start, goal, blocked):
        """Shortest permitted route on the door graph: the cost of crossing a space is the straight-line
        distance between the door used to enter it and the door used to leave it (entrance point and
        goal-room centre at the two ends). Rooms are only crossed when they allow transit."""
        import math
        xy = self.xy

        def d(p, q):
            return math.hypot(p[0] - q[0], p[1] - q[1])
        if start in blocked and start != goal:
            pass                              # the robot can always leave the space it stands in
        p0 = self.entrance_xy if start == self.entrance else xy[start]
        if start == goal:
            return [start], 0.0
        best, prev, pq = {}, {}, []
        for c, _ in self.adj.get(start, []):
            if c in blocked:
                continue
            w = d(p0, xy[c])
            if w < best.get(c, 1e18):
                best[c], prev[c] = w, (None, start)
                heapq.heappush(pq, (w, c, start))
        end = None
        while pq:
            dist, c, came = heapq.heappop(pq)
            if dist > best.get(c, 1e18) + 1e-9:
                continue
            if c == "__goal__":
                end = dist
                break
            nxt = [z for z in self.conn_spaces[c] if z != came]
            for z in nxt:
                if z in blocked:
                    continue
                if z == goal:
                    w = dist + d(xy[c], xy[goal])
                    if w < best.get("__goal__", 1e18):
                        best["__goal__"], prev["__goal__"] = w, (c, goal)
                        heapq.heappush(pq, (w, "__goal__", goal))
                    continue
                if z not in self.transit:
                    continue                  # rooms are not crossed unless they allow transit
                for c2, _ in self.adj.get(z, []):
                    if c2 == c or c2 in blocked:
                        continue
                    w = dist + d(xy[c], xy[c2])
                    if w < best.get(c2, 1e18) - 1e-9:
                        best[c2], prev[c2] = w, (c, z)
                        heapq.heappush(pq, (w, c2, z))
        if end is None:
            return None, None
        path, node = [goal], "__goal__"
        while True:
            pc, sp = prev[node]
            if pc is None:
                path.append(start) if path[-1] != start else None
                break
            path.append(pc)
            prev_space = prev[pc][1]
            path.append(prev_space)
            node = pc
            if prev[pc][0] is None:
                break
        path = path[::-1]
        dedup = [path[0]]
        for n in path[1:]:
            if n != dedup[-1]:
                dedup.append(n)
        return dedup, end

    def norm_lines(self, ids):
        return [f"{i}: {self.text.get(i, 'requester constraint ' + i)}" for i in sorted(set(ids))]

    # ---------------------------------------------------------------- query
    def query(self, role, goal, now="10:00", day="Tue", states=None, avoid=(), start=None):
        states, avoid, start = states or {}, list(avoid), start or self.entrance
        note = []
        if start in avoid:
            avoid = [a for a in avoid if a != start]
            note.append(f"The robot is already in {start}; the wish to avoid it cannot apply.")
        arb = self.arbitrate(role, now, day, states, avoid)
        out = dict(env=self.key, role=role, time=f"{day} {now}", states=states, goal=goal,
                   avoid=avoid, explanation=note)
        evac = bool(arb["evacuate"])
        if evac:
            out["explanation"] += ["Evacuation obligation active, the request is suspended:"] + \
                self.norm_lines(arb["evacuate"])
            goal, avoid = self.exit, []
            arb = self.arbitrate(role, now, day, states, [])
            # in an emergency only physical safety rules still bind (observed closed gates, blocked passages,
            # active machines); access rights and timetables do not stop an evacuation
            arb["forbidden"] = {e: ns for e, ns in arb["forbidden"].items()
                                if any(self.level.get(n) == 3 for n in ns)}
            out["status"] = "evacuate"
            out["explanation"].append("During evacuation only safety rules apply; regulation rules are suspended.")
        if goal in arb["forbidden"] and not evac:
            ids = [n for n in arb["forbidden"][goal] if not n.startswith("req(")]
            out["status"] = "refused"
            out["explanation"] += [f"The goal {goal} ({self.names[goal]}) is forbidden for {role}:"] + \
                self.norm_lines(ids)
            beaten = [f"{n} was overridden by {m}" for n, e, m in arb["defeated"] if e == goal]
            out["explanation"] += beaten
            return out
        hard = {e for e, ns in arb["forbidden"].items() if any(not n.startswith("req(") for n in ns)}
        req = {e for e, ns in arb["forbidden"].items() if all(n.startswith("req(") for n in ns)}
        path, length = self.plan(start, goal, hard | req)
        dropped = []
        if path is None and avoid:
            for k in range(1, len(avoid) + 1):
                for sub in itertools.combinations(avoid, k):
                    keep = req - self.expand(sub)
                    path, length = self.plan(start, goal, hard | keep)
                    if path:
                        dropped = list(sub)
                        break
                if path:
                    break
        if path is None:
            # every forbidden element whose removal alone would open a route, with the rules behind it
            keys = [e for e in hard if e != goal]
            single = [e for e in keys if self.plan(start, goal, hard - {e})[0] is not None]
            if single:
                blockers = sorted({n for e in single for n in arb["forbidden"][e] if not n.startswith("req(")})
            else:
                free, _ = self.plan(start, goal, set())
                blockers = sorted({n for e in (free or []) for n in arb["forbidden"].get(e, [])
                                   if not n.startswith("req(")})
            out["status"] = "infeasible"
            out["explanation"] += [f"No permitted route to {goal}. Each of these rules closes a way that would "
                                   f"otherwise be open:"] + self.norm_lines(blockers)
            return out
        out.setdefault("status", "relaxed" if dropped else "ok")
        if dropped:
            out["explanation"].append(f"No route satisfies every request constraint; minimal relaxation: "
                                      f"drop 'avoid {', '.join(dropped)}'.")
        out["route"] = path
        out["length_m"] = round(length, 1)
        out["gates_used"] = [n for n in path if self.conn_label.get(n)]
        out["waypoints"] = [[round(self.xy[n][0], 2), round(self.xy[n][1], 2)]
                            for n in path if n not in self.spaces or n == goal]
        for gid in sorted(self.conn_label):
            ns = [n for n in arb["forbidden"].get(gid, []) if not n.startswith("req(")]
            if ns:
                what = "Passage" if "may block" in str(self.conn_label[gid]) else "Gate"
                verb = "blocked" if what == "Passage" else "closed"
                out["explanation"].append(f"{what} {gid} is {verb} now: " + "; ".join(self.norm_lines(ns)))
        why = arb["permitted"].get(goal, [])
        if why:
            out["explanation"].append(f"Goal permitted by " + "; ".join(self.norm_lines(why)))
        for n, e, m in arb["defeated"]:
            if e == goal:
                out["explanation"].append(f"{n} does not apply here: overridden by {m}.")
        obl = []
        for nid, (act, val, where) in arb["obliged"].items():
            on = [n for n in path if n in where]
            if on and act != "evacuate":
                obl.append(dict(norm=nid, action=act, value=val or None, spaces=on))
        out["obligations"] = obl
        return out

    def expand(self, ids):
        return set(ids)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("env")
    ap.add_argument("--role", required=True)
    ap.add_argument("--goal", required=True)
    ap.add_argument("--time", default="10:00")
    ap.add_argument("--day", default="Tue")
    ap.add_argument("--avoid", nargs="*", default=[])
    ap.add_argument("--state", nargs="*", default=[], help="var=value")
    a = ap.parse_args()
    states = dict(s.split("=") for s in a.state)
    print(json.dumps(World(a.env).query(a.role, a.goal, a.time, a.day, states, a.avoid), indent=2))


if __name__ == "__main__":
    main()
