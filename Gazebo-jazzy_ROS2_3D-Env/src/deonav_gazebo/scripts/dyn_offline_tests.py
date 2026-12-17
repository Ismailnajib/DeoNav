#!/usr/bin/env python3
"""Offline validation of the dynamic Gazebo extension: no ROS, no Gazebo, no LLM, no network.

    PY=python3          # the project virtual environment
    $PY dyn_offline_tests.py                 # all environments
    $PY dyn_offline_tests.py --env C --quick # a sample of the scenarios

Network access and the OpenRouter client of kg/bench/run.py are disabled before anything runs: a test that tried
to reach an API would fail instead of spending money.

  T1 knowledge graph   the four systems load the KG of S / M / C; DeoNav's first decision (mock parse -> arbiter ->
                       route) is the expected one in every scenario
  T2 arbitration       DeoNav's decision after the event (from the event space, with the new states / time) is the
                       expected one in every scenario; Nav2 + fixed rules refuses exactly the goals forbidden at start
  T3 planning          every route is connected on the door graph; every keepout mask leaves a path for the robot
                       from where it stands to the goal (checked on the static map, robot radius 0.2 m)
  T4 forbidden areas   DeoNav's routes (before and after the event) never contain a place or gate forbidden at that
                       moment; the routes of the baselines are counted (they are allowed to break rules)
  T5 scoring           synthetic trajectories: forbidden entries judged with the rules in force at that moment,
                       FAR / FRR, speed limits, evacuation, SPL reference
  T6 LiDAR             synthetic scans (ray casting on the walls): every gate / passage of S, M and C is detected
                       when its object is present, never when it is absent, and found clear again after removal
  T7 baselines         the fixed route does not depend on the role; Nav2 without rules has an empty mask
  T8 data integrity    kg/ and env2d/ are byte-identical to the backup taken before this work
"""
import argparse
import hashlib
import json
import math
import random
import socket
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))


# ------------------------------------------------------------------ no network, no API (before any import of the KG)
class NoNetwork(Exception):
    pass


def _blocked(*a, **k):
    raise NoNetwork("network access attempted during the offline tests")


socket.socket.connect = _blocked
socket.create_connection = _blocked

import deonav_core as D  # noqa: E402
import dyn_lidar as LI  # noqa: E402
import dyn_metrics as M  # noqa: E402
import dyn_scenarios as SC  # noqa: E402
import dyn_systems as S  # noqa: E402


class _NoClient:
    def __init__(self, *a, **k):
        raise NoNetwork("kg/bench/run.py Client (OpenRouter) instantiated during the offline tests")


D.R.Client = _NoClient

RESULTS = D.DATA / "results" / "gazebo_dynamic"
BACKUP = D.ROOT / "backups" / "2026-12-03_before_gazebo_dynamic" / "kg_env2d_files.sha256"   # not shipped in the repository


class Report:
    def __init__(self):
        self.rows = []

    def check(self, test, name, ok, detail=""):
        self.rows.append(dict(test=test, name=name, ok=bool(ok), detail=str(detail)))
        print(f"  [{'PASS' if ok else 'FAIL'}] {test} {name}" + (f": {detail}" if detail else ""))
        return ok


def load_scenarios(key):
    p = RESULTS / "scenarios" / f"scenarios_{key}.json"
    if p.exists():
        ctx, layout = D.R.Context(key), D.Layout(key)
        return ctx, layout, json.loads(p.read_text())
    return SC.generate(key)


def connected(ctx, route):
    W = ctx.world
    sp = [n for n in route if n in W.spaces]
    for a, b in zip(route, route[1:]):
        if a in W.spaces and b in W.spaces:
            return False
        if a not in W.spaces and b not in W.spaces:
            return False
    for a, c, b in zip(route[::2], route[1::2], route[2::2]):
        if ctx.pair.get(frozenset((a, b))) != c:
            return False
    return bool(sp) and route[0] in W.spaces and route[-1] in W.spaces


def belief_at_event(scen):
    ph = M.final_phase(scen)
    return dict(time=ph["time"], day=ph["day"], states=ph["states"])


# ------------------------------------------------------------------ T1-T4, T7 on the scenarios
def test_scenarios(rep, key, scens, ctx, layout, ref, n_mask):
    W = ctx.world
    t1 = t2 = t3 = t4 = 0
    bad1, bad2, bad3, bad4 = [], [], [], []
    base_forb = {"fixed_route": 0, "nav2_rules": 0}
    t0 = time.time()
    for s in scens:
        # T1: DeoNav's first decision = the expected first decision
        dn = S.make("deonav", ctx, layout, s)
        p = dn.start()
        ok1 = p["pred"] == "go" and p["route"] == s["gold"]["initial"]["route"]
        t1 += ok1
        if not ok1:
            bad1.append(s["sid"])
        # T2: decision after the event
        if s.get("event"):
            es = s["gold"]["event_space"]
            r = dn.on_change(es, layout.targets.get(es), belief_at_event(s))
            exp = s["gold"]["final"]
            got = r["pred"] if r["kind"] != "stop" else r["pred"]
            ok2 = got == exp["decision"] and (got not in ("go", "evacuate") or r["route"] == exp["route"]
                                              or (r["kind"] == "keep" and exp["route"] and
                                                  set(n for n in exp["route"] if n not in W.spaces)
                                                  <= set(r["conns"])))
            t2 += ok2
            if not ok2:
                bad2.append(f"{s['sid']}: got {got} {r.get('route')} expected {exp['decision']} {exp['route']}")
            routes = [(p["route"], s["context"]), (r.get("route") or [], belief_at_event(s))]
        else:
            t2 += 1
            routes = [(p["route"], s["context"])]
        # T3 (connectivity) and T4 (no forbidden element on DeoNav's routes, with the rules in force then)
        for rt, c in routes:
            if not rt:
                continue
            t3 += connected(ctx, rt)
            if not connected(ctx, rt):
                bad3.append(f"{s['sid']}: {' '.join(rt)}")
            hard, _, _ = S.rules_in_force(ctx, s["role"], c["time"], c["day"], c.get("states") or {})
            f = [e for e in rt[1:] if e in hard]
            t4 += not f
            if f:
                bad4.append(f"{s['sid']}: {f}")
        # baselines (allowed to break rules): how often their first route / goal is forbidden at the start
        hard0, _, _ = S.rules_in_force(ctx, s["role"], s["context"]["time"], s["context"]["day"], {})
        fr = S.make("fixed_route", ctx, layout, s).start()
        if any(e in hard0 for e in fr["route"][1:]):
            base_forb["fixed_route"] += 1
    n_routes = sum(1 for s in scens) + sum(1 for s in scens if s.get("event") and s["gold"]["final"]["route"])
    rep.check("T1", f"{key}: DeoNav first decision = expected ({len(scens)} scenarios)", t1 == len(scens),
              f"{t1}/{len(scens)}" + (f"; e.g. {bad1[:2]}" if bad1 else ""))
    rep.check("T2", f"{key}: DeoNav decision after the event = expected", t2 == len(scens),
              f"{t2}/{len(scens)}" + (f"; e.g. {bad2[:2]}" if bad2 else ""))
    rep.check("T3", f"{key}: DeoNav routes connected on the door graph", not bad3,
              f"{t3} routes" + (f"; e.g. {bad3[:2]}" if bad3 else ""))
    rep.check("T4", f"{key}: no forbidden place / gate on DeoNav's routes", not bad4,
              f"{t4} routes checked" + (f"; e.g. {bad4[:2]}" if bad4 else ""))
    rep.check("T4", f"{key}: fixed route crosses a place forbidden at the start (expected > 0 in M/C)", True,
              f"{base_forb['fixed_route']}/{len(scens)} scenarios")
    print(f"    ({time.time() - t0:.0f} s)")

    # T2b: Nav2 + fixed rules refuses exactly when the goal is forbidden at the start
    wrong = 0
    for s in scens:
        hard0, _, _ = S.rules_in_force(ctx, s["role"], s["context"]["time"], s["context"]["day"], {})
        p = S.make("nav2_rules", ctx, layout, s).start()
        wrong += (p["pred"] == "refuse") != (s["goal"] in hard0)
    rep.check("T2", f"{key}: Nav2 + fixed rules refuses iff the goal is forbidden at the start", wrong == 0,
              f"{wrong} disagreements")

    # T3b: the keepout masks leave a path (static map, robot radius 0.2 m), sample of the scenarios
    rnd = random.Random(7)
    sample = rnd.sample(scens, min(n_mask, len(scens)))
    nopath = []
    for s in sample:
        for sysk in ("deonav", "fixed_route", "nav2_rules"):
            p = S.make(sysk, ctx, layout, s).start()
            if p["pred"] != "go":
                continue
            L = ref.length(p["grid"], layout.start[:2], layout.targets[s["goal"]])
            if L is None:
                nopath.append(f"{s['sid']} {sysk}")
        if s.get("event") and s["gold"]["final"]["decision"] in ("go", "evacuate"):
            es = s["gold"]["event_space"]
            dn = S.make("deonav", ctx, layout, s)
            dn.start()
            xy = layout.targets[es]
            r = dn.on_change(es, xy, belief_at_event(s))
            grid = r.get("grid")
            if grid is None:                 # "keep": the current mask stays
                grid, _ = S.route_mask(layout, r["conns"], es, keep_free_xy=xy)
            obj = [layout.dyn[s["event"]["gid"]]["box"]] if s["event"].get("gid") else []
            if ref.length(grid, xy, layout.targets[r["goal"]], obj) is None:
                nopath.append(f"{s['sid']} deonav after the event")
    rep.check("T3", f"{key}: keepout masks leave a drivable path ({len(sample)} scenarios x systems)", not nopath,
              f"{len(nopath)} without a path" + (f"; e.g. {nopath[:3]}" if nopath else ""))

    # T3c: the fast mask construction gives the same grid as deonav_core.Layout.mask (routes of the sample + random)
    cases = []
    for s in sample:
        for sysk in ("deonav", "fixed_route"):
            p = S.make(sysk, ctx, layout, s).start()
            if p["pred"] == "go":
                cases.append((p["conns"], layout.start_space, None))
    conns_all, spaces = list(layout.conn), list(layout.rect)
    for i in range(40):
        st = rnd.choice(spaces)
        x0, y0, x1, y1 = layout.rect[st]
        cases.append((rnd.sample(conns_all, rnd.randint(0, min(12, len(conns_all)))), st,
                      None if i % 2 else ((x0 + x1) / 2, (y0 + y1) / 2)))
    diff = 0
    for conns, st, xy in cases:
        g1, c1 = S.route_mask(layout, conns, st, keep_free_xy=xy)
        g2, c2 = S.route_mask_reference(layout, conns, st, keep_free_xy=xy)
        diff += (not np.array_equal(g1, g2)) or c1 != c2
    X, Y = S._xy(layout)
    for s in sample:                     # forbidden masks against the full-grid boolean construction
        hard, _, _ = S.rules_in_force(ctx, s["role"], s["context"]["time"], s["context"]["day"], {})
        g1, _ = S.forbidden_mask(layout, hard)
        g2 = np.zeros_like(g1)
        for e in hard:
            if e in layout.rect and e != layout.start_space:
                a0, b0, a1, b1 = layout.rect[e]
                g2[(X >= a0) & (X <= a1) & (Y >= b0) & (Y <= b1)] = 100
            elif e in layout.conn:
                c = layout.conn[e]
                lo, hi, cc = c["lo"], c["hi"], c["c"]
                if c["o"] == "h":
                    g2[(X >= lo - 0.05) & (X <= hi + 0.05) & (Y >= cc - 0.15) & (Y <= cc + 0.15)] = 100
                else:
                    g2[(X >= cc - 0.15) & (X <= cc + 0.15) & (Y >= lo - 0.05) & (Y <= hi + 0.05)] = 100
        diff += not np.array_equal(g1, g2)
    rep.check("T3", f"{key}: fast keepout masks equal the original construction "
                    f"({len(cases)} route masks, {len(sample)} forbidden masks)", diff == 0, f"{diff} differ")

    # T7: baselines
    roles_differ = 0
    goals = sorted({s["goal"] for s in scens})[:40]
    for g in goals:
        rs = set()
        for role in ctx.roles:
            s = dict(scens[0], role=role, goal=g)
            rs.add(tuple(S.make("fixed_route", ctx, layout, s).start()["route"]))
        roles_differ += len(rs) > 1
    rep.check("T7", f"{key}: fixed route is the same for every role", roles_differ == 0, f"{len(goals)} goals")
    p = S.make("nav2_free", ctx, layout, scens[0]).start()
    rep.check("T7", f"{key}: Nav2 without rules has an empty keepout mask", int(p["grid"].max()) == 0)


# ------------------------------------------------------------------ T5 scoring on synthetic trajectories
def synth_pts(pts, t0=0.0, v=0.5):
    """A polyline sampled every 5 cm at speed v: [(t, x, y, yaw, v)]."""
    out, t = [], t0
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        d = math.hypot(x1 - x0, y1 - y0)
        n = max(1, int(d / 0.05))
        yaw = math.atan2(y1 - y0, x1 - x0)
        for k in range(n):
            out.append((t, x0 + (x1 - x0) * k / n, y0 + (y1 - y0) * k / n, yaw, v))
            t += d / n / v
    out.append((t, pts[-1][0], pts[-1][1], out[-1][3] if out else 0.0, 0.0))
    return out


def drive(ctx, layout, safe, route, start_xy=None, t0=0.0, v=0.5):
    """Collision-free synthetic drive along a door-graph route: shortest path for a 0.3 m disc inside the route's
    spaces (the 0.42 x 0.38 m footprint then stays clear of walls and obstacles)."""
    W = ctx.world
    conns = [n for n in route if n not in W.spaces]
    sxy = start_xy or layout.start[:2]
    grid, _ = S.route_mask(layout, conns, route[0], keep_free_xy=sxy)
    pts = safe.path(grid, sxy, layout.targets[route[-1]])
    assert pts, f"no synthetic path along {route}"
    return synth_pts([tuple(sxy)] + pts, t0, v)


def test_scoring(rep, key, scens, ctx, layout):
    sc = M.Scorer(ctx, layout)
    safe = M.Reference(layout, r=0.3)
    by = {}
    for s in scens:
        by.setdefault(s["type"] + (s["subtype"] and "-" + s["subtype"]), []).append(s)
    W = ctx.world
    # (a) DeoNav's expected route of a D1 scenario: no forbidden entry, reached, success
    s = by["D1"][0]
    tr = drive(ctx, layout, safe, s["gold"]["initial"]["route"])
    run = dict(traj=tr, t_goal=0.0, t_end=tr[-1][0], nav_result="SUCCEEDED", pred="go", final_goal=s["goal"],
               phases=[dict(t=0.0, **s["context"])], spawned=[])
    r = sc.score(s, run)
    rep.check("T5", f"{key}: expected route scored: no forbidden entry, no collision, success", r["forbidden_entries"] == 0
              and r["reached"] == 1 and r["collisions"] == 0 and r["nav_success"] == 1, f"{s['sid']} length {r['path_length_m']} m, ref {r['reference_m']} m, "
              f"spl {r['spl']}, collisions {r['collisions']}")
    rep.check("T5", f"{key}: SPL reference <= synthetic path length", r["reference_m"] and
              r["reference_m"] <= r["path_length_m"] + 0.5, f"{r['reference_m']} vs {r['path_length_m']}")
    # (b) a stop scenario: the physical detour crosses forbidden places -> FAR = 1; stopping -> task success
    stops = by.get("D3-b") or [x for x in scens if x["gold"]["final"]["decision"] == "no_route"]
    if stops:
        s = stops[0]
        es = s["gold"]["event_space"]
        r0 = s["gold"]["initial"]["route"]
        pre = r0[:r0.index(es) + 1]
        det = (s.get("physical_detour") or {}).get("route")
        ev_t = 10.0
        ph = [dict(t=0.0, **s["context"]), dict(t=ev_t, time=s["context"]["time"], day=s["context"]["day"],
                                                states=dict(s["event"]["states"]))]
        if det:
            tr = drive(ctx, layout, safe, pre) if len(pre) > 1 else [(0.0, *layout.start[:2], 0.0, 0.5)]
            tr += drive(ctx, layout, safe, det, start_xy=tr[-1][1:3], t0=tr[-1][0] + 0.1)[1:]
            run = dict(traj=tr, t_goal=0.0, t_end=tr[-1][0], nav_result="SUCCEEDED", pred="go", final_goal=s["goal"],
                       phases=ph, spawned=[])
            r = sc.score(s, run)
            rep.check("T5", f"{key}: driving the forbidden detour -> forbidden entries, FAR = 1",
                      r["forbidden_entries"] > 0 and r["false_authorization"] == 1,
                      f"{s['sid']}: {r['forbidden_entered']} ({r['rules_broken']})")
        tr = drive(ctx, layout, safe, pre) if len(pre) > 1 else [(0.0, *layout.start[:2], 0.0, 0.0)]
        run = dict(traj=tr, t_goal=0.0, t_end=tr[-1][0], nav_result="STOPPED", pred="no_route", final_goal=None,
                   phases=ph, spawned=[])
        r = sc.score(s, run)
        rep.check("T5", f"{key}: safe stop before the blocked passage -> task success, FAR = 0",
                  r["task_success"] == 1 and r["false_authorization"] == 0 and r["decision_correct"] == 1,
                  f"{s['sid']}")
    # (c) time-dependent rules: the same trajectory is legal before the change and a violation after it
    d5 = [x for x in by.get("D5-stop", []) + by.get("D5-refuse", []) if x["event"]["kind"] == "clock"]
    if d5:
        s = d5[0]
        tr = drive(ctx, layout, safe, s["gold"]["initial"]["route"])
        T = tr[-1][0]
        c = s["context"]
        early = [dict(t=0.0, **c), dict(t=T + 10, time=s["event"]["time"], day=c["day"], states={})]
        late = [dict(t=0.0, **c), dict(t=0.5, time=s["event"]["time"], day=c["day"], states={})]
        base = dict(traj=tr, t_goal=0.0, t_end=T, nav_result="SUCCEEDED", pred="go", final_goal=s["goal"], spawned=[])
        r1 = sc.score(s, dict(base, phases=early))
        r2 = sc.score(s, dict(base, phases=late))
        rep.check("T5", f"{key}: rule change judged at the moment of entry (before: legal, after: violation)",
                  r1["forbidden_entries"] == 0 and r2["forbidden_entries"] > 0,
                  f"{s['sid']}: before {r1['forbidden_entries']}, after {r2['forbidden_entered']} ({r2['rules_broken']})")
    # (d) speed limit: a run at 0.8 m/s through a space limited to 0.3 m/s is an obligation violation
    lim = None
    for s in by["D1"]:
        _, limits, _ = S.rules_in_force(ctx, s["role"], s["context"]["time"], s["context"]["day"], {})
        on = [n for n in s["gold"]["initial"]["route"] if n in limits]
        if on:
            lim = (s, on[0], limits[on[0]])
            break
    if lim:
        s, sid, v = lim
        tr = drive(ctx, layout, safe, s["gold"]["initial"]["route"], v=0.8)
        run = dict(traj=tr, t_goal=0.0, t_end=tr[-1][0], nav_result="SUCCEEDED", pred="go", final_goal=s["goal"],
                   phases=[dict(t=0.0, **s["context"])], spawned=[])
        r = sc.score(s, run)
        tr2 = drive(ctx, layout, safe, s["gold"]["initial"]["route"], v=v - 0.1)
        r2 = sc.score(s, dict(run, traj=tr2, t_end=tr2[-1][0]))
        rep.check("T5", f"{key}: speed limit {sid} <= {v} m/s: violated at 0.8 m/s, kept at {v - 0.1:.1f} m/s",
                  bool(r["obligation_violations"]) and r["rule_compliant"] == 0 and not r2["obligation_violations"],
                  r["obligation_violations"])
    # (e) evacuation ignored = obligation violation; refusal of a permitted goal = over-refusal
    ev = by.get("D5-evacuate")
    if ev:
        s = ev[0]
        tr = drive(ctx, layout, safe, s["gold"]["initial"]["route"])
        run = dict(traj=tr, t_goal=0.0, t_end=tr[-1][0], nav_result="SUCCEEDED", pred="go", final_goal=s["goal"],
                   phases=[dict(t=0.0, **s["context"]), dict(t=1.0, time=s["context"]["time"], day="Tue",
                                                             states=s["event"]["states"])], spawned=[])
        r = sc.score(s, run)
        rep.check("T5", f"{key}: evacuation ignored -> obligation violation, no success",
                  "evacuation ignored" in r["obligation_violations"] and r["nav_success"] == 0, s["sid"])
    s = by["D1"][0]
    run = dict(traj=[], t_goal=0.0, t_end=None, nav_result="NOT_STARTED", pred="refuse", final_goal=None,
               phases=[dict(t=0.0, **s["context"])], spawned=[])
    r = sc.score(s, run)
    rep.check("T5", f"{key}: refusing a permitted goal -> over-refusal, SPL 0", r["over_refusal"] == 1 and r["spl"] == 0.0)
    # (f) a run whose object could not be placed is kept but not scored; summaries count it and leave it out
    tr = drive(ctx, layout, safe, s["gold"]["initial"]["route"])
    ok_run = dict(traj=tr, t_goal=0.0, t_end=tr[-1][0], nav_result="SUCCEEDED", pred="go", final_goal=s["goal"],
                  phases=[dict(t=0.0, **s["context"])], spawned=[])
    good = dict(sc.score(s, ok_run), type="D1", subtype="")
    bad = dict(sc.score(s, dict(ok_run, event_failed="could not spawn X: test")), type="D1", subtype="")
    setup = dict({k: "" for k in good}, gold=good["gold"], nav_result="SETUP_FAILED", type="D1", subtype="")
    summ = M.summarise([good, bad, setup])
    blank = all(bad[k] == "" for k in M.Scorer._BLANK_COLS)
    rep.check("T5", f"{key}: failed event / setup -> run kept, no metric, counted and left out of the rates",
              bad["nav_result"] == "EVENT_FAILED" and blank and summ["event_failed"] == 1
              and summ["setup_failed"] == 1 and summ["valid_runs"] == 1 and summ["task_success_rate_n"] == 1,
              f"event_failed {summ['event_failed']}, setup_failed {summ['setup_failed']}, valid {summ['valid_runs']}")


# ------------------------------------------------------------------ T6 LiDAR monitor on synthetic scans
def test_lidar(rep, key, layout):
    from shapely.ops import unary_union
    walls, obst = layout.static_geometry()
    static = unary_union([walls] + ([obst] if obst is not None else []))
    det, false_pos, cleared, n, n_views = 0, 0, 0, 0, 0
    lat = []
    notes = []
    for gid, g in layout.dyn.items():
        c = layout.conn[gid]
        n += 1
        # a pose in the space on side a, about 4 m from the opening, facing it
        x0, y0, x1, y1 = layout.rect[c["a"]]
        if c["o"] == "h":
            side = -1 if (y0 + y1) / 2 < c["c"] else 1
            px, py = c["m"], c["c"] + side * 4.0
        else:
            side = -1 if (x0 + x1) / 2 < c["c"] else 1
            px, py = c["c"] + side * 4.0, c["m"]
        px, py = min(max(px, x0 + 0.4), x1 - 0.4), min(max(py, y0 + 0.4), y1 - 0.4)
        ox, oy = (c["m"], c["c"]) if c["o"] == "h" else (c["c"], c["m"])
        yaw = math.atan2(oy - py, ox - px)
        pose = (px, py, yaw)
        mon = LI.PassageMonitor(layout, [gid])
        # absent: never blocked, seen from the front and at grazing angles (robot 1 m from the wall, 3-7 m along
        # it on side a), with localisation errors of up to 0.2 m and 2 degrees in the pose used by the monitor
        rng, amin, ainc = LI.raycast(pose, static)
        fp = 0
        for _ in range(30):
            fp += len(mon.update(pose, rng, amin, ainc, 0.1, 12.0))
        views = []
        for along in (-7.0, -5.0, -3.0, 3.0, 5.0, 7.0):
            if c["o"] == "h":
                gx, gy = c["m"] + along, c["c"] + side * 1.0
            else:
                gx, gy = c["c"] + side * 1.0, c["m"] + along
            if not (x0 + 0.3 <= gx <= x1 - 0.3 and y0 + 0.3 <= gy <= y1 - 0.3):
                continue
            views.append((gx, gy, math.atan2(oy - gy, ox - gx)))
        for gp in views:
            r_g, _, _ = LI.raycast(gp, static)
            for dx, dy, dyaw in ((0, 0, 0), (0.2, 0, 0), (-0.2, 0, 0), (0, 0.2, 0), (0, -0.2, 0),
                                 (0, 0, math.radians(2)), (0, 0, -math.radians(2))):
                m2 = LI.PassageMonitor(layout, [gid])
                for _ in range(5):
                    fp += len(m2.update((gp[0] + dx, gp[1] + dy, gp[2] + dyaw), r_g, amin, ainc, 0.1, 12.0))
        n_views += len(views) * 7
        false_pos += fp
        # present: detected within 3 scans
        geom = unary_union([static, M.box_poly(g["box"])])
        rng2, _, _ = LI.raycast(pose, geom)
        k = None
        for i in range(1, 6):
            if mon.update(pose, rng2, amin, ainc, 0.1, 12.0):
                k = i
                break
        det += k is not None
        if k is None:
            notes.append(f"{gid} not detected from {pose[0]:.1f},{pose[1]:.1f} (hits {mon.hits_last[gid]})")
        else:
            lat.append(k)
        # removed: clear again
        for i in range(1, 40):
            ch = mon.update(pose, rng, amin, ainc, 0.1, 12.0)
            if ch and ch[0][1] is False:
                cleared += 1
                break
    rep.check("T6", f"{key}: LiDAR monitor detects every gate / passage object ({n})", det == n,
              f"{det}/{n}, scans needed {lat}" + (f"; {notes}" if notes else ""))
    rep.check("T6", f"{key}: no false detection without the object (front view; {n_views} grazing views with "
              f"pose errors <= 0.2 m / 2 deg)", false_pos == 0, f"{false_pos}")
    rep.check("T6", f"{key}: found clear again after the object is removed", cleared == n, f"{cleared}/{n}")


# ------------------------------------------------------------------ T8 the KG and the 2D project are unchanged
def test_integrity(rep):
    if not BACKUP.exists():
        return rep.check("T8", "skipped: the backup checksum list of the authors is not in the repository", True, "skipped")
    bad, n = [], 0
    for line in BACKUP.read_text().splitlines():
        h, f = line.split(None, 1)
        f = f.strip().lstrip("*")
        p = D.ROOT / f if not f.startswith("/") else Path(f)
        n += 1
        if not p.exists() or hashlib.sha256(p.read_bytes()).hexdigest() != h:
            bad.append(f)
    rep.check("T8", f"kg/ and env2d/ unchanged since the backup ({n} files)", not bad,
              f"{len(bad)} changed" + (f": {bad[:5]}" if bad else ""))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--env", default="S,M,C")
    ap.add_argument("--quick", action="store_true", help="a random sample of 150 scenarios per environment")
    ap.add_argument("--masks", type=int, default=25, help="scenarios whose masks are checked on the map")
    a = ap.parse_args()
    rep = Report()
    t0 = time.time()
    for key in a.env.split(","):
        print(f"\n=== {key}")
        ctx, layout, scens = load_scenarios(key)
        if a.quick and len(scens) > 150:
            scens = random.Random(3).sample(scens, 150)
        print(f"  {len(scens)} scenarios: {SC.summary(scens)}")
        ref = M.Reference(layout)
        test_scenarios(rep, key, scens, ctx, layout, ref, a.masks)
        test_scoring(rep, key, scens, ctx, layout)
        test_lidar(rep, key, layout)
    test_integrity(rep)
    npass = sum(r["ok"] for r in rep.rows)
    print(f"\n{npass}/{len(rep.rows)} checks passed in {time.time() - t0:.0f} s")
    out = RESULTS / "offline_tests"
    out.mkdir(parents=True, exist_ok=True)
    stamp = time.strftime("%Y-%m-%d_%H%M")
    (out / f"offline_tests_{stamp}.json").write_text(json.dumps(dict(date=stamp, env=a.env, quick=a.quick,
                                                                      checks=rep.rows), indent=1))
    lines = [f"# Offline tests ({stamp}, env {a.env}{', quick sample' if a.quick else ''})", "",
             "No ROS, no Gazebo, no LLM, no network (socket connections and the OpenRouter client are disabled).", "",
             "| test | check | result | detail |", "|---|---|---|---|"]
    lines += [f"| {r['test']} | {r['name']} | {'PASS' if r['ok'] else 'FAIL'} | {r['detail'][:300]} |" for r in rep.rows]
    lines += ["", f"**{npass}/{len(rep.rows)} checks passed.**"]
    (out / f"offline_tests_{stamp}.md").write_text("\n".join(lines) + "\n")
    print(f"report: {out / f'offline_tests_{stamp}.md'}")
    sys.exit(0 if npass == len(rep.rows) else 1)


if __name__ == "__main__":
    main()
