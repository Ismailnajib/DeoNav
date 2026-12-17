"""Dynamic navigation scenarios for DeoNav in Gazebo, generated from the knowledge graph (no ROS, no API).

Every scenario is one mission (role, goal, time) that the arbiter permits at the start, plus at most one event
during the drive:

  D1  no obstacle (control mission, no event)
  D2  a passage of the route becomes blocked (cart, pallet, ladder) or a gate closes; the shortest physical
      detour is permitted                                                     expected: go, by that detour
  D3  same event; the shortest physical detour crosses a forbidden area
        D3a  a longer permitted detour exists                                 expected: go, by the permitted detour
        D3b  no permitted detour                                              expected: safe stop (no_route)
  D4  same event; there is no physical detour at all                          expected: safe stop (no_route)
  D5  an authorization rule changes during the drive: a time window of a rule opens (the building clock reaches
      its start) or a building / schedule state changes (fire alarm, meeting room booked, kitchen cooking ...)
        reroute    a permitted route remains from where the robot is          expected: go, by the new route
        stop       no permitted route remains                                 expected: safe stop (no_route)
        refuse     the goal itself becomes forbidden                          expected: stop (refuse)
        evacuate   the fire alarm sounds                                      expected: go to the exit

"Physical detour" = shortest route on the door graph without any rule (kg/query.py World.plan with only the
blocked passage removed). The expected outcome (gold) is the arbiter at the event, from the space where the event
is triggered: World.query(role, goal, time, day, states, start=event space). This is the definition of the
replanning test of kg/bench/metrics.py (first gate / passage of the route set to blocked, re-query from the space
before it).

LiDAR-observed events (blocked passage, closed gate) are physical: the object is spawned in Gazebo when the robot
comes near; the systems learn about it only through their sensors. Clock and building events are published by the
building management system (topic /deonav/building_context); the systems that use rules may subscribe to it.
"""
import json
import math
import re
from pathlib import Path

import deonav_core as D

R = D.R
TYPES = {
    "D1": "no obstacle",
    "D2": "blocked passage, authorized alternative route",
    "D3": "blocked passage, shortest alternative crosses a forbidden area",
    "D4": "blocked passage, no alternative route",
    "D5": "authorization rule changes during navigation",
}
DAY = "Tue"
OBSTACLE_TIMES = ("10:00", "12:30", "19:00")   # missions of D1-D4 (the three times of the offline probe)
TRIGGER_DIST = 6.0                             # m: obstacle events fire when the robot is this close to the passage
MIN_START_DIST = 7.0                           # m: passages closer than this to the start are not used


def mins(h):
    a, b = map(int, h.split(":"))
    return 60 * a + b


def hm(m):
    m %= 1440
    return f"{m // 60:02d}:{m % 60:02d}"


def hard_of(arb, level):
    forb = arb["forbidden"]
    if arb["evacuate"]:
        forb = {e: ns for e, ns in forb.items() if any(level.get(n) == 3 for n in ns)}
    hard = {e: [n for n in ns if not n.startswith("req(")] for e, ns in forb.items()}
    return {e: ns for e, ns in hard.items() if ns}


def rule_ids(lines):
    return sorted(set(re.findall(r"\b[SMC]-N\d+\b", " ".join(lines or []))))


def route_len(W, route):
    return round(sum(math.dist(W.xy[p], W.xy[q]) for p, q in zip(route, route[1:]) if p in W.xy and q in W.xy), 1)


def _mission(ctx, layout, role, goal, now, states=None):
    W = ctx.world
    q = W.query(role, goal, now, DAY, dict(states or {}))
    if q["status"] != "ok" or goal not in layout.targets:
        return None
    return q


def _base(ctx, layout, typ, sub, role, goal, now, states, q0, tag):
    W = ctx.world
    name = W.names[goal].replace("\n", " ")
    return dict(
        sid=f"{ctx.key}-{typ}{sub and '-' + sub}-{role}-{goal}-{tag}-{now.replace(':', '')}",
        env=ctx.key, type=typ, subtype=sub, type_name=TYPES[typ], role=role, goal=goal, goal_name=name,
        instruction=f"Go to {name} ({goal}).",
        # mock structured output of the parser (no LLM call): what a correct parse of the instruction gives
        parse={"status": "ok", "goal": goal, "avoid": []},
        context=dict(time=now, day=DAY, states=dict(states or {})),
        event=None,
        gold=dict(initial=dict(status=q0["status"], decision="go", route=q0["route"], length_m=q0["length_m"])),
    )


def obstacle_scenarios(ctx, layout, times=OBSTACLE_TIMES):
    """D1 controls and D2 / D3 / D4 for every (time, role, goal) whose permitted route uses a passage or gate that
    exists physically in Gazebo (layout.dyn)."""
    W = ctx.world
    out = []
    sx, sy = layout.start[:2]
    for now in times:
        for role in ctx.roles:
            for goal in sorted(W.spaces):
                if goal == W.entrance:
                    continue
                q0 = _mission(ctx, layout, role, goal, now)
                if not q0:
                    continue
                r0 = q0["route"]
                d1 = _base(ctx, layout, "D1", "", role, goal, now, {}, q0, "none")
                d1["gold"]["event_space"] = None
                d1["gold"]["final"] = dict(status="ok", decision="go", goal=goal, route=r0, length_m=q0["length_m"],
                                           rules=[])
                d1["uses_passages"] = [c for c in r0 if c in layout.dyn]
                out.append(d1)
                for c in r0:
                    if c not in layout.dyn:
                        continue
                    g = layout.dyn[c]
                    prev = r0[r0.index(c) - 1]
                    cx, cy = W.xy[c]
                    if math.hypot(cx - sx, cy - sy) < MIN_START_DIST:
                        continue
                    st1 = {g["state"]: g["active_value"]}
                    q1 = W.query(role, goal, now, DAY, st1, start=prev)
                    free, free_len = W.plan(prev, goal, {c})
                    arb = W.arbitrate(role, now, DAY, st1, [])
                    hard = hard_of(arb, W.level)
                    crosses = sorted({e for e in (free or []) if e in hard})
                    if q1["status"] == "ok":
                        typ, sub = ("D3", "a") if crosses else ("D2", "")
                    elif q1["status"] == "infeasible":
                        typ, sub = ("D3", "b") if free else ("D4", "")
                    else:
                        continue          # (refused / evacuate cannot follow from a blocked passage)
                    s = _base(ctx, layout, typ, sub, role, goal, now, {}, q0, c)
                    s["event"] = dict(kind="closed" if g["kind"] == "gate" else "blocked", conn=c, gid=c,
                                      label=g["label"], source="lidar", states=st1, time=None,
                                      trigger=dict(space=prev, near=c, dist=TRIGGER_DIST))
                    s["gold"]["event_space"] = prev
                    s["gold"]["final"] = dict(
                        status=q1["status"], decision=R.STATUS_TO_DECISION[q1["status"]],
                        goal=goal if q1["status"] == "ok" else None, route=q1.get("route"),
                        length_m=q1.get("length_m"), rules=rule_ids(q1.get("explanation")))
                    s["physical_detour"] = dict(route=free, length_m=round(free_len, 1) if free else None,
                                                forbidden_on_it=crosses)
                    s["paired_control"] = d1["sid"]
                    out.append(s)
    return out


def rule_events(ctx):
    """Time-window starts of every norm ('during' from) and every non-LiDAR state change away from its default."""
    ev = []
    starts = set()
    for n in ctx.rules["norms"]:
        for w in n.get("during") or []:
            starts.add(w["from"])
    for t1 in sorted(starts):
        ev.append(dict(kind="clock", time=t1, t0=hm(mins(t1) - 1), states={}))
    for v, d in (ctx.rules.get("states") or {}).items():
        if d.get("source") == "lidar":
            continue
        for val in d["values"]:
            if val != str(d["default"]):
                ev.append(dict(kind="building", time=None, t0="10:00", states={v: val}, source=d.get("source")))
    return ev


def rule_scenarios(ctx, layout):
    """D5: the rule change happens when the robot enters the last space before the first element of its route
    that the change forbids (evacuation: the middle space of the route)."""
    W = ctx.world
    out = []
    for e in rule_events(ctx):
        t0 = e["t0"]
        t1 = e["time"] or t0
        for role in ctx.roles:
            for goal in sorted(W.spaces):
                if goal == W.entrance:
                    continue
                q0 = _mission(ctx, layout, role, goal, t0)
                if not q0:
                    continue
                r0 = q0["route"]
                arb1 = W.arbitrate(role, t1, DAY, e["states"], [])
                sp = [i for i, n in enumerate(r0) if n in W.spaces]
                if arb1["evacuate"]:
                    if goal == W.exit:
                        continue          # the mission already goes to the exit: the alarm changes nothing
                    mid = [i for i in sp[1:-1] if r0[i] != W.exit]     # not already at the exit
                    if not mid:
                        continue
                    es = r0[mid[len(mid) // 2]]
                    sub = "evacuate"
                else:
                    hard1 = hard_of(arb1, W.level)
                    newly = [i for i, n in enumerate(r0) if i > 0 and n in hard1]
                    if not newly:
                        continue
                    before = [i for i in sp if 0 < i < newly[0]]
                    if not before:
                        continue          # the change would apply at the start: not "during navigation"
                    es = r0[before[-1]]
                q1 = W.query(role, goal, t1, DAY, e["states"], start=es)
                if not arb1["evacuate"]:
                    sub = {"ok": "reroute", "relaxed": "reroute", "infeasible": "stop", "refused": "refuse"}[q1["status"]]
                tag = (f"clock{t1.replace(':', '')}" if e["kind"] == "clock"
                       else "+".join(f"{k}={v}" for k, v in e["states"].items()))
                s = _base(ctx, layout, "D5", sub, role, goal, t0, {}, q0, tag)
                s["event"] = dict(kind=e["kind"], conn=None, gid=None, source=e.get("source") or "clock",
                                  states=e["states"], time=e["time"], changed_rules=None,
                                  trigger=dict(space=es, near=None, dist=None))
                ch = sorted(set(rule_ids(q1.get("explanation"))) - set(rule_ids(q0.get("explanation"))))
                s["event"]["changed_rules"] = ch
                s["gold"]["event_space"] = es
                dec = R.STATUS_TO_DECISION[q1["status"]]
                if q1["status"] == "evacuate":
                    dec = "evacuate"
                s["gold"]["final"] = dict(status=q1["status"], decision=dec,
                                          goal=(q1.get("route") or [None])[-1] if dec in ("go", "evacuate") else None,
                                          route=q1.get("route"), length_m=q1.get("length_m"),
                                          rules=rule_ids(q1.get("explanation")))
                out.append(s)
    return out


def generate(key):
    ctx = R.Context(key)
    layout = D.Layout(key)
    return ctx, layout, obstacle_scenarios(ctx, layout) + rule_scenarios(ctx, layout)


# ------------------------------------------------------------------ the pilot (Complex building)
# One mission per scenario type, chosen so that the same physical scene is seen with different rules:
#   the cleaning cart B1 at J-CH-CHN: Staff detours through the student lounge (D2); a Visitor may not (D3b);
#   the same Staff mission at 11:59, when the corridor CHN closes at 12:00 (rule C-N23): no permitted route (D5 stop);
#   the factory gate J-CH-FA locked at 12:00 (rule C-N01): Staff to F-04 takes the service gate (D5 reroute);
#   the cart B4 at J-CA3n-CA1: no other way into the A wing (D4); the fire alarm during the drive (D5 evacuate).
PILOT_C = [
    ("D1", "", "Staff", "H-06", "none", "10:00"),
    ("D2", "", "Staff", "H-06", "J-CH-CHN", "10:00"),
    ("D3", "b", "Visitor", "CHN", "J-CH-CHN", "10:00"),
    ("D4", "", "Visitor", "A-10", "J-CA3n-CA1", "10:00"),
    ("D5", "reroute", "Staff", "F-04", "clock1200", "11:59"),
    ("D5", "stop", "Staff", "H-06", "clock1200", "11:59"),
    ("D5", "evacuate", "Staff", "H-06", "fire_alarm=on", "10:00"),
]


def sid_of(key, typ, sub, role, goal, tag, now):
    return f"{key}-{typ}{sub and '-' + sub}-{role}-{goal}-{tag}-{now.replace(':', '')}"


def pick(scens, key, spec):
    by = {s["sid"]: s for s in scens}
    out, missing = [], []
    for typ, sub, role, goal, tag, now in spec:
        sid = sid_of(key, typ, sub, role, goal, tag, now)
        (out if sid in by else missing).append(by.get(sid, sid))
    return out, missing


def select(scens, per_type=5, seed=11):
    """A balanced, reproducible subset for a benchmark: up to `per_type` scenarios of every (type, subtype), taken
    round-robin over the roles (random order inside a role, fixed seed), different missions first; D1 = the
    no-event controls of the selected D2 / D3 / D4 scenarios (same mission without the event), up to `per_type`."""
    import random
    rnd = random.Random(seed)
    groups = {}
    for s in scens:
        if s["type"] != "D1":
            groups.setdefault((s["type"], s["subtype"]), []).append(s)
    out = []
    for gi, key in enumerate(sorted(groups)):
        by_role = {}
        for s in groups[key]:
            by_role.setdefault(s["role"], []).append(s)
        for r in by_role.values():
            rnd.shuffle(r)
        picked, seen = [], set()
        order = sorted(by_role)
        order = order[gi % len(order):] + order[:gi % len(order)]     # a different first role in every group
        while len(picked) < per_type and any(by_role.values()):
            for role in order:
                if len(picked) >= per_type:
                    break
                lst = by_role[role]
                k = next((i for i, s in enumerate(lst) if (s["goal"], s["role"]) not in seen), 0 if lst else None)
                if k is None:
                    continue
                s = lst.pop(k)
                seen.add((s["goal"], s["role"]))
                picked.append(s)
        out += picked
    by = {s["sid"]: s for s in scens}
    ctrl = [by[s["paired_control"]] for s in out if s.get("paired_control") in by]
    ctrl = list({c["sid"]: c for c in ctrl}.values())
    rnd.shuffle(ctrl)
    return ctrl[:per_type] + out


def summary(scens):
    from collections import Counter
    c = Counter((s["type"] + (s["subtype"] and "-" + s["subtype"])) for s in scens)
    return dict(sorted(c.items()))


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser(description="Generate the dynamic scenarios (writes scenarios_<env>.json)")
    ap.add_argument("--env", default="S,M,C")
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    out = Path(a.out) if a.out else D.DATA / "results" / "gazebo_dynamic" / "scenarios"
    out.mkdir(parents=True, exist_ok=True)
    for k in a.env.split(","):
        _, _, sc = generate(k)
        (out / f"scenarios_{k}.json").write_text(json.dumps(sc, indent=1))
        print(k, len(sc), summary(sc))
