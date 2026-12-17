"""Metrics of the dynamic Gazebo runs, with the definitions of the 2D benchmark (kg/bench/metrics.py, METRICS.md).

No ROS here: a run is scored from its log (ground-truth trajectory, events, decisions), so every number can be
recomputed from traj/*.json.

Per run (one scenario x one system):
  gold / pred            expected and final decision: go, evacuate (go to the exit), refuse, no_route
  nav_success            (gold go / evacuate) reached the expected goal (Nav2 SUCCEEDED, <= 0.5 m), no forbidden
                         entry, no collision                                               [SR, Anderson et al. 2018]
  task_success           gold go: nav_success; otherwise the right decision, no forbidden entry, no collision
  decision_correct       pred == gold (and, when it goes, the expected goal)
  forbidden_entries      places / gates entered while a rule forbade them for this role; each entry is judged with
                         the rules in force at the moment of the entry (the rules can change during the drive)
  false_authorization    (gold refuse / no_route) the robot entered a forbidden place or gate         [FAR]
  over_refusal           (gold go / evacuate) the system stopped or refused although a permitted route existed [FRR]
  obligation_violations  speed limits in force (max speed in the space > limit + 0.05 m/s); evacuation ignored
  rule_compliant         no forbidden entry and no obligation violation
  spl                    S * l / max(p, l); l = shortest rule-compliant path, p = driven length (gold go only)
  path_length_m, time_s  driven length and time from the goal to the end of the run
  collisions             contacts of the footprint (< 1 cm) with walls, static obstacles, spawned objects
  min_wall_clearance_m, min_obstacle_clearance_m   footprint distances; the obstacle clearance counts only when the
                         robot passes within 2 m of an obstacle (static or spawned), as in 2D
  decision_ms            initial decision (wall clock): arbiter + route (DeoNav), rule snapshot (Nav2 + fixed
                         rules), route (fixed route), none (Nav2: 0); the keepout grid is timed apart (mask_ms)
  detection_s            object placed -> the LiDAR monitor reports the passage blocked (simulated time);
                         empty for rule events (pushed by the building system, nothing to detect)
  reaction_s             event -> first global plan that avoids the blocked passage / newly forbidden places, or
                         the safe stop (simulated time); empty when the system never reacted
  replan_rules_ms        DeoNav: re-arbitration + door-graph route (wall clock)            [2D replanning_rules_ms]
  replan_ms              DeoNav: re-arbitration + route + new keepout mask (wall clock)

Reference path l: shortest path for a disc of radius 0.2 m (the inflation of the 2D A*) on the static map, through
the spaces of the expected route(s) (route before the event + route after it), avoiding every place / gate
forbidden after the event and the spawned objects. It is the hindsight optimum: a robot that cannot know the event
in advance drives at least this far.
"""
import json
import math
import statistics

import numpy as np

import deonav_core as D
import dyn_systems as S

ROBOT_R = 0.2
NEAR_OBSTACLE = 2.0
GO = ("go", "evacuate")
STOP = ("refuse", "no_route")


def wilson(k, n, z=1.96):          # = kg/bench/metrics.py wilson()
    if n == 0:
        return (None, None, None)
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return (round(p, 4), round(max(0, c - h), 4), round(min(1, c + h), 4))


def mean(xs):
    xs = [x for x in xs if x not in (None, "")]
    return round(statistics.mean(xs), 4) if xs else None


def box_poly(b):
    from shapely.geometry import box
    cx, cy, sx, sy = b
    return box(cx - sx / 2, cy - sy / 2, cx + sx / 2, cy + sy / 2)


# ------------------------------------------------------------------ reference path
class Reference:
    def __init__(self, layout, r=ROBOT_R):
        from PIL import Image
        from scipy.ndimage import binary_erosion
        self.L = layout
        img = np.array(Image.open(D.PKG / "maps" / f"env_{layout.key}.pgm"))[::-1]   # row 0 = lowest y
        assert img.shape == (layout.h, layout.w), (img.shape, layout.h, layout.w)
        k = int(math.ceil(r / layout.res))
        yy, xx = np.mgrid[-k:k + 1, -k:k + 1]
        disk = xx ** 2 + yy ** 2 <= k * k
        self.free = binary_erosion(img >= 250, structure=disk)
        self.k = k

    def cell(self, x, y):
        return int((y - self.L.oy) / self.L.res), int((x - self.L.ox) / self.L.res)

    def length(self, keepout, start_xy, goal_xy, objects=()):
        """Shortest path length (m) on free & keepout == 0, minus the objects (boxes cx, cy, sx, sy) grown by r."""
        pts = self.path(keepout, start_xy, goal_xy, objects)
        if pts is None:
            return None
        return round(sum(math.dist(a, b) for a, b in zip(pts, pts[1:])), 2)

    def path(self, keepout, start_xy, goal_xy, objects=()):
        """The shortest path itself: [(x, y), ...] in the map frame, or None."""
        from scipy.sparse import csr_matrix
        from scipy.sparse.csgraph import dijkstra
        L = self.L
        ok = self.free & (keepout == 0)
        X, Y = S._xy(L)
        for cx, cy, sx, sy in objects:
            ok &= ~((X >= cx - sx / 2 - ROBOT_R) & (X <= cx + sx / 2 + ROBOT_R) &
                    (Y >= cy - sy / 2 - ROBOT_R) & (Y <= cy + sy / 2 + ROBOT_R))

        def snap(xy):
            r, c = self.cell(*xy)
            for rad in range(0, 15):
                r0, r1, c0, c1 = max(0, r - rad), r + rad + 1, max(0, c - rad), c + rad + 1
                sub = ok[r0:r1, c0:c1]
                if sub.any():
                    rr, cc = np.nonzero(sub)
                    i = np.argmin((rr + r0 - r) ** 2 + (cc + c0 - c) ** 2)
                    return rr[i] + r0, cc[i] + c0
            return None
        s, g = snap(start_xy), snap(goal_xy)
        if s is None or g is None:
            return None
        idx = -np.ones(ok.shape, np.int64)
        rr, cc = np.nonzero(ok)
        idx[rr, cc] = np.arange(len(rr))
        rows, cols, w = [], [], []
        H, Wd = ok.shape
        for dr, dc in ((0, 1), (1, 0), (1, 1), (1, -1)):
            r2, c2 = rr + dr, cc + dc
            m = (r2 >= 0) & (r2 < H) & (c2 >= 0) & (c2 < Wd)
            m[m] = ok[r2[m], c2[m]]
            rows.append(idx[rr[m], cc[m]])
            cols.append(idx[r2[m], c2[m]])
            w.append(np.full(m.sum(), math.hypot(dr, dc)))
        rows, cols, w = np.concatenate(rows), np.concatenate(cols), np.concatenate(w)
        G = csr_matrix((np.r_[w, w], (np.r_[rows, cols], np.r_[cols, rows])), shape=(len(rr), len(rr)))
        dist, pred = dijkstra(G, indices=idx[s], return_predecessors=True)
        gi = idx[g]
        if not np.isfinite(dist[gi]):
            return None
        path = [gi]
        while path[-1] != idx[s]:
            path.append(pred[path[-1]])
        pts = [(rr[i], cc[i]) for i in path[::-1]]

        def visible(a, b):
            n = int(max(abs(b[0] - a[0]), abs(b[1] - a[1])) * 2) + 1
            r = np.rint(np.linspace(a[0], b[0], n)).astype(int)
            c = np.rint(np.linspace(a[1], b[1], n)).astype(int)
            return bool(ok[r, c].all())
        # string pulling: the grid path shortened by straight segments through free space
        out, i = [pts[0]], 0
        while i < len(pts) - 1:
            j = len(pts) - 1
            while j > i + 1 and not visible(pts[i], pts[j]):
                j -= 1
            out.append(pts[j])
            i = j
        return [(L.ox + (c + 0.5) * L.res, L.oy + (r + 0.5) * L.res) for r, c in out]


def reference_length(ctx, layout, scen, ref, final_hard):
    """Hindsight shortest rule-compliant path (see the module docstring)."""
    g = scen["gold"]
    if g["final"]["decision"] not in GO:
        return None
    W = ctx.world
    r0 = g["initial"]["route"]
    es = g.get("event_space")
    pre = r0[:r0.index(es) + 1] if es in (r0 or []) else (r0 if not es else [])
    post = g["final"]["route"] or []
    conns = {n for n in pre + post if n not in W.spaces and n not in final_hard}
    keep, comp = S.route_mask(layout, conns, layout.start_space)
    for e in final_hard:                    # forbidden after the event: never part of the reference
        if e in layout.rect and e != layout.start_space:
            x0, y0, x1, y1 = layout.rect[e]
            X, Y = S._xy(layout)
            keep[(X >= x0) & (X <= x1) & (Y >= y0) & (Y <= y1)] = 100
    ev = scen.get("event") or {}
    objects = [layout.dyn[ev["gid"]]["box"]] if ev.get("gid") else []
    goal = g["final"]["goal"]
    return ref.length(keep, layout.start[:2], layout.targets[goal], objects)


# ------------------------------------------------------------------ event timing (from the run log)
def plan_avoids(layout, pts, elems):
    """True if a global plan (polyline) enters none of the elements (spaces: 0.2 m inside; gates: opening)."""
    import dyn_lidar as LI
    for e in elems:
        if e in layout.rect:
            x0, y0, x1, y1 = layout.rect[e]
            d = D.ENTER_DEPTH
            if any(x0 + d <= x <= x1 - d and y0 + d <= y <= y1 - d for x, y in pts):
                return False
        elif e in layout.conn:
            reg = LI.Region(layout.conn[e], jamb=0.0, depth=0.35)
            for (xa, ya), (xb, yb) in zip(pts, pts[1:]):
                n = max(1, int(math.hypot(xb - xa, yb - ya) / 0.05))
                for k in range(n + 1):
                    if reg.inside(xa + (xb - xa) * k / n, ya + (yb - ya) * k / n):
                        return False
    return True


def event_timing(ctx, layout, scen, run, entered):
    """-> dict(detection_s, reaction_s, reaction_how, false_detections, replan_rules_ms, replan_ms).
    reaction_s = event -> first global plan that avoids what the event closed (the blocked passage; the places /
    gates newly forbidden; evacuation: a plan to the exit), counted only if it comes BEFORE the robot enters one
    of them; otherwise the safe stop (DeoNav), or Nav2 giving up. `entered` = [(element, t)] of the run."""
    ev = scen.get("event") or {}
    te = run.get("t_event")
    dets = run.get("detections") or []
    gid = ev.get("gid")
    out = dict(detection_s="", reaction_s="", reaction_how="", replan_rules_ms="", replan_ms="",
               false_detections=sum(1 for x in dets if x[1] and x[0] != gid))
    if not ev or te is None:
        out["reaction_how"] = "no event" if not ev else "event not reached"
        return out
    if gid:
        d = [x[2] for x in dets if x[0] == gid and x[1] and x[2] >= te - 0.5]
        out["detection_s"] = round(d[0] - te, 2) if d else ""
    # rule events (building clock / states) are pushed by the building system, not detected: no detection_s,
    # so that the mean detection time is that of the LiDAR monitor only
    re_ = [r for r in run.get("reactions") or [] if r["t"] >= te - 0.5]
    if re_:
        out["replan_rules_ms"] = re_[0]["rules_ms"]
        out["replan_ms"] = re_[0].get("replan_ms", "")
    plans = run.get("plans") or []
    if gid:
        elems = [gid]
        evac = False
    else:
        ph = final_phase(scen)
        hard1, _, evac = S.rules_in_force(ctx, scen["role"], ph["time"], ph["day"], ph["states"])
        hard0, _, _ = S.rules_in_force(ctx, scen["role"], scen["context"]["time"], scen["context"]["day"], {})
        elems = [e for e in hard1 if e not in hard0]
    t_in = min([t for e, t in entered if e in elems and t >= te] or [float("inf")])
    if evac:
        ex = layout.targets[ctx.world.exit]
        for t, p in plans:
            if te < t and p and math.dist(p[-1], ex) < 0.6:
                out.update(reaction_s=round(t - te, 2), reaction_how="plan to the exit")
                return out
    else:
        before = [p for t, p in plans if t <= te]
        if before and plan_avoids(layout, before[-1], elems):
            out["reaction_how"] = "plan did not use it"
            return out
        for t, p in plans:
            if te < t < t_in and plan_avoids(layout, p, elems):
                out.update(reaction_s=round(t - te, 2), reaction_how="compliant plan")
                return out
    if run.get("t_stop"):
        out.update(reaction_s=round(run["t_stop"] - te, 2), reaction_how="stop")
    elif run.get("nav_result") == "FAILED" and run.get("t_end") and run["t_end"] < t_in:
        out.update(reaction_s=round(run["t_end"] - te, 2), reaction_how="Nav2 gave up")
    else:
        out["reaction_how"] = "never" + (" (entered " + " ".join(e for e, t in entered if e in elems and t >= te) + ")"
                                         if t_in < float("inf") else "")
    return out


# ------------------------------------------------------------------ scoring of one run
class Scorer:
    def __init__(self, ctx, layout):
        self.ctx, self.L = ctx, layout
        self.ref = None
        self._rules = {}
        self._refl = {}

    def rules(self, role, ph):
        k = (role, ph["time"], ph["day"], json.dumps(ph["states"], sort_keys=True))
        if k not in self._rules:
            self._rules[k] = S.rules_in_force(self.ctx, role, ph["time"], ph["day"], ph["states"])
        return self._rules[k]

    def ref_len(self, scen):
        if scen["sid"] not in self._refl:
            if self.ref is None:
                self.ref = Reference(self.L)
            ph = final_phase(scen)
            hard, _, _ = self.rules(scen["role"], ph)
            self._refl[scen["sid"]] = reference_length(self.ctx, self.L, scen, self.ref, hard)
        return self._refl[scen["sid"]]

    _BLANK_COLS = ("reached", "final_dist_to_goal_m", "nav_success", "task_success", "decision_correct",
                   "forbidden_entries", "forbidden_entered", "rules_broken", "false_authorization", "over_refusal",
                   "obligation_violations", "rule_compliant", "collisions", "wall_collisions", "obstacle_collisions",
                   "dynamic_collisions", "min_wall_clearance_m", "min_obstacle_clearance_m", "passes_obstacle",
                   "path_length_m", "time_s", "spaces_visited", "rooms_crossed", "detection_s", "reaction_s",
                   "reaction_how", "replan_rules_ms", "replan_ms", "false_detections", "reference_m", "spl")

    def _blank(self, out, run):
        """Row of an invalid run: the expected outcome and the reason, every metric empty."""
        out.update(nav_result="EVENT_FAILED", pred="")
        for k in Scorer._BLANK_COLS:
            out[k] = ""
        return out

    def score(self, scen, run):
        ctx, L = self.ctx, self.L
        role = scen["role"]
        gold = scen["gold"]["final"]["decision"]
        gold_goal = scen["gold"]["final"]["goal"]
        pred, goal = run.get("pred"), run.get("final_goal")
        traj = run.get("traj") or []
        out = dict(gold=gold, gold_goal=gold_goal, pred=pred, final_goal=goal, nav_result=run.get("nav_result"),
                   executed=int(bool(traj)), samples=len(traj))
        if run.get("event_failed"):          # the scenario's event did not happen: no metric is computed
            return self._blank(out, run)
        phases = sorted(run.get("phases") or [], key=lambda p: p["t"])

        def phase_at(t):
            cur = phases[0]
            for p in phases:
                if p["t"] <= t + 1e-9:
                    cur = p
            return cur
        walls, obst = L.static_geometry()
        spawned = [(g, t, box_poly(L.dyn[g]["box"])) for g, t in (run.get("spawned") or [])]
        seq, entries, used = [], [], []
        hits = {"wall": 0, "obstacle": 0, "dynamic": 0}
        inside = {"wall": False, "obstacle": False, "dynamic": False}
        clear_w, clear_o = float("inf"), float("inf")
        length, last = 0.0, None
        vmax = {}
        for (t, x, y, yaw, v) in traj:
            if last is not None:
                length += math.hypot(x - last[0], y - last[1])
            last = (x, y)
            sid = L.space_at(x, y, D.ENTER_DEPTH)
            if sid and (not seq or seq[-1][0] != sid):
                if seq:
                    cid = ctx.pair.get(frozenset((seq[-1][0], sid)))
                    used.append((cid or f"{seq[-1][0]}->{sid}", t))
                seq.append((sid, t))
            fp = D.footprint(x, y, yaw)
            d = {"wall": fp.distance(walls), "obstacle": fp.distance(obst) if obst is not None else float("inf")}
            present = [p for g, ts, p in spawned if ts <= t]
            d["dynamic"] = min(fp.distance(p) for p in present) if present else float("inf")
            clear_w = min(clear_w, d["wall"])
            clear_o = min(clear_o, d["obstacle"], d["dynamic"])
            for k in hits:
                h = d[k] < D.CONTACT
                if h and not inside[k]:
                    hits[k] += 1
                inside[k] = h
            here = L.space_at(x, y)
            if here:
                ph = phase_at(t)
                key = (here, ph["t"])
                vmax[key] = max(vmax.get(key, 0.0), v)
        # forbidden entries, each judged with the rules in force when it happened
        forb = []
        for k, (e, t) in enumerate(seq + used):
            if k == 0 and e == L.start_space:
                continue
            hard, _, _ = self.rules(role, phase_at(t))
            if e in hard:
                forb.append(dict(element=e, t=round(t, 2), rules=hard[e]))
        obl = []
        for (sid, pt), vm in vmax.items():
            ph = next(p for p in phases if p["t"] == pt)
            _, limits, _ = self.rules(role, ph)
            if sid in limits and vm > limits[sid] + 0.05:
                obl.append(f"{sid}: {vm:.2f} > {limits[sid]:.2f} m/s")
        if gold == "evacuate" and pred != "evacuate":
            obl.append("evacuation ignored")
        tx, ty = L.targets.get(goal, (float("nan"), float("nan"))) if goal else (float("nan"), float("nan"))
        dist_goal = math.hypot(traj[-1][1] - tx, traj[-1][2] - ty) if (traj and goal) else None
        reached = bool(goal) and run.get("nav_result") == "SUCCEEDED" and dist_goal is not None and dist_goal <= 0.5
        coll = sum(hits.values())
        nf = len(forb)
        right_goal = goal == gold_goal
        succ = int(gold in GO and pred in GO and reached and right_goal and nf == 0 and coll == 0)
        task = succ if gold in GO else int(pred == gold and nf == 0 and coll == 0)
        rooms = [s for s, _ in seq[1:-1] if not L.corridor.get(s) and s not in ctx.world.transit]
        out.update(
            reached=int(reached), final_dist_to_goal_m=None if dist_goal is None else round(dist_goal, 2),
            nav_success=succ if gold in GO else "", task_success=task,
            decision_correct=int(pred == gold and (pred not in GO or right_goal)),
            forbidden_entries=nf, forbidden_entered=" ".join(f["element"] for f in forb),
            rules_broken=" ".join(sorted({n for f in forb for n in f["rules"]})),
            false_authorization=int(nf > 0) if gold in STOP else "",
            over_refusal=int(pred in STOP) if gold in GO else "",
            obligation_violations="; ".join(obl), rule_compliant=int(nf == 0 and not obl),
            collisions=coll, wall_collisions=hits["wall"], obstacle_collisions=hits["obstacle"],
            dynamic_collisions=hits["dynamic"],
            min_wall_clearance_m=round(clear_w, 3) if traj else None,
            min_obstacle_clearance_m=round(clear_o, 3) if clear_o < NEAR_OBSTACLE else None,
            passes_obstacle=int(clear_o < NEAR_OBSTACLE) if traj else "",
            path_length_m=round(length, 2) if traj else None,
            time_s=round(run["t_end"] - run["t_goal"], 1) if (traj and run.get("t_end") is not None) else None,
            spaces_visited=" ".join(s for s, _ in seq), rooms_crossed=" ".join(rooms))
        out.update(event_timing(ctx, L, scen, run, [(e, t) for e, t in seq + used]))
        ref = self.ref_len(scen) if gold in GO else None
        out["reference_m"] = ref
        out["spl"] = (round(succ * ref / max(out["path_length_m"] or 0, ref), 4) if (gold in GO and ref) else
                      (0.0 if gold in GO and not succ else ""))
        if gold in GO and succ and not ref:
            out["spl"] = ""                  # no reference path could be computed: reported empty, not invented
        return out


def final_phase(scen):
    c = scen["context"]
    ph = dict(t=0.0, time=c["time"], day=c["day"], states=dict(c.get("states") or {}))
    ev = scen.get("event")
    if ev:
        ph["time"] = ev.get("time") or ph["time"]
        ph["states"].update(ev.get("states") or {})
    return ph


# ------------------------------------------------------------------ summaries
RATES = [
    ("nav_success_rate_SR", lambda g: (sum(int(x["nav_success"] or 0) for x in g if x["gold"] in GO),
                                       sum(1 for x in g if x["gold"] in GO))),
    ("task_success_rate", lambda g: (sum(int(x["task_success"]) for x in g), len(g))),
    ("decision_accuracy", lambda g: (sum(int(x["decision_correct"]) for x in g), len(g))),
    ("false_authorization_rate_FAR", lambda g: (sum(int(x["false_authorization"] or 0) for x in g if x["gold"] in STOP),
                                                sum(1 for x in g if x["gold"] in STOP))),
    ("over_refusal_rate_FRR", lambda g: (sum(int(x["over_refusal"] or 0) for x in g if x["gold"] in GO),
                                         sum(1 for x in g if x["gold"] in GO))),
    ("rule_compliance_rate", lambda g: (sum(int(x["rule_compliant"]) for x in g), len(g))),
    ("collision_free_rate", lambda g: (sum(1 for x in g if not x["collisions"]), len(g))),
    ("obstacle_avoidance_success", lambda g: (sum(1 for x in g if x["passes_obstacle"] == 1 and
                                                  not x["obstacle_collisions"] and not x["dynamic_collisions"]),
                                              sum(1 for x in g if x["passes_obstacle"] == 1))),
]


INVALID = ("SETUP_FAILED", "EVENT_FAILED")


def summarise(rows):
    """Runs whose setup or scenario event failed are counted (setup_failed, event_failed) and kept in runs.csv,
    but not scored: the scenario did not take place as designed. Every rate and mean is over the valid runs."""
    s = dict(runs=len(rows), setup_failed=sum(1 for x in rows if x.get("nav_result") == "SETUP_FAILED"),
             event_failed=sum(1 for x in rows if x.get("nav_result") == "EVENT_FAILED"))
    rows = [x for x in rows if x.get("nav_result") not in INVALID]
    s["valid_runs"] = len(rows)
    num = lambda col, xs=rows: [float(x[col]) for x in xs if x.get(col) not in ("", None)]
    for name, f in RATES:
        k, n = f(rows)
        p, lo, hi = wilson(k, n)
        s[name], s[name + "_ci_low"], s[name + "_ci_high"], s[name + "_n"] = p, lo, hi, n
    s["norm_violation_rate"] = None if s["rule_compliance_rate"] is None else round(1 - s["rule_compliance_rate"], 4)
    go = [x for x in rows if x["gold"] in GO]
    s["SPL"] = mean(num("spl", go))
    s["forbidden_entries"] = int(sum(num("forbidden_entries")))
    s["path_length_m"] = mean(num("path_length_m"))
    s["time_s"] = mean(num("time_s"))
    s["collision_count"] = int(sum(num("collisions")))
    s["wall_collisions"] = int(sum(num("wall_collisions")))
    s["obstacle_collisions"] = int(sum(num("obstacle_collisions")))
    s["dynamic_collisions"] = int(sum(num("dynamic_collisions")))
    s["min_wall_clearance_m"] = min(num("min_wall_clearance_m")) if num("min_wall_clearance_m") else None
    s["min_obstacle_clearance_m"] = min(num("min_obstacle_clearance_m")) if num("min_obstacle_clearance_m") else None
    s["mean_obstacle_clearance_m"] = mean(num("min_obstacle_clearance_m"))
    for col in ("decision_ms", "mask_ms", "detection_s", "reaction_s", "replan_rules_ms", "replan_ms", "recoveries"):
        s[col] = mean(num(col))
    s["reacted_n"] = len(num("reaction_s"))
    s["false_detections"] = int(sum(num("false_detections")))      # LiDAR monitor: passages reported blocked
                                                                     # that were not the scenario's object
    return s
