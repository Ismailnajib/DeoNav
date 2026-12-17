"""The four systems compared in the dynamic Gazebo scenarios (decision logic only: no ROS here).

  fixed_route  Fixed Route baseline. One route per destination, computed once on the door graph (shortest route,
               no role, no time, no state, no rule). Nav2 may only use the spaces of that route (keepout mask) and
               never replans through another door: if the route is blocked, Nav2 fails and the robot stops.
  nav2_free    Nav2 without authorization rules. The goal is sent to Nav2 on the free map; Nav2 replans around
               whatever its LiDAR sees, through any door or room.
  nav2_rules   Nav2 with fixed authorization rules. The arbiter of the knowledge graph is evaluated once, at the
               start (role, time, states): forbidden places and gates become keepout zones, a forbidden goal is
               refused, the speed limits in force at the start are applied. Nav2 replans around obstacles inside
               that fixed mask; the rules are never updated during the drive.
  deonav       DeoNav. Parse (here a mock structured output, no LLM call) -> clingo arbiter over the OWL 2 knowledge
               graph -> certified door-graph route, keepout mask of that route, obligations (speed limits).
               During the drive: a LiDAR monitor turns observed passages / gates into knowledge-graph states, and
               the building clock / building states are received; on every change the arbiter and the route are
               computed again from the space where the robot is (World.query(start=...)): new route mask and
               replan, or safe stop with the explanation when no permitted route is left.

Every system receives the same mission (role, goal, start context). Only DeoNav uses the instruction parse.
"""
import copy
import time

import numpy as np

import deonav_core as D

R = D.R
SYSTEMS = ["fixed_route", "nav2_free", "nav2_rules", "deonav"]
NAMES = {"fixed_route": "Fixed route", "nav2_free": "Nav2 (no rules)", "nav2_rules": "Nav2 + fixed rules",
         "deonav": "DeoNav"}


# ------------------------------------------------------------------ rules in force (same view as deonav_core.situation)
def rules_in_force(ctx, role, now, day, states):
    """-> hard-forbidden elements {element: [norm ids]}, speed limits {space: m/s}, evacuation flag."""
    arb = ctx.world.arbitrate(role, now, day, {k: str(v) for k, v in (states or {}).items()}, [])
    forb = arb["forbidden"]
    if arb["evacuate"]:      # during an evacuation only the safety rules bind (kg/query.py)
        forb = {e: ns for e, ns in forb.items() if any(ctx.world.level.get(n) == 3 for n in ns)}
    hard = {e: [n for n in ns if not n.startswith("req(")] for e, ns in forb.items()}
    hard = {e: ns for e, ns in hard.items() if ns}
    limits = {}
    for nid, (act, val, where) in arb["obliged"].items():
        if act == "speed_limit":
            for sid in where:
                limits[sid] = min(limits.get(sid, 9.0), val)
    return hard, limits, bool(arb["evacuate"])


# ------------------------------------------------------------------ keepout masks
def _xy(layout):
    if getattr(layout, "_XY", None) is None:
        xs = layout.ox + (np.arange(layout.w) + 0.5) * layout.res
        ys = layout.oy + (np.arange(layout.h) + 0.5) * layout.res
        layout._XY = np.meshgrid(xs, ys)
    return layout._XY


def _axes(layout):
    if getattr(layout, "_AX", None) is None:
        layout._AX = (layout.ox + (np.arange(layout.w) + 0.5) * layout.res,
                      layout.oy + (np.arange(layout.h) + 0.5) * layout.res)
    return layout._AX


def _span(v, lo, hi, strict):
    """Index slice of the cell centres v (increasing) with lo <= v <= hi (lo < v < hi if strict): the same cells as
    the boolean test of deonav_core.Layout.mask on the meshgrid, since that test is separable in x and y."""
    sel = np.flatnonzero((v > lo) & (v < hi)) if strict else np.flatnonzero((v >= lo) & (v <= hi))
    return slice(int(sel[0]), int(sel[-1]) + 1) if sel.size else slice(0, 0)


def _box(layout, x0, x1, y0, y1, strict=False):
    xs, ys = _axes(layout)
    return _span(ys, y0, y1, strict), _span(xs, x0, x1, strict)


def _free_disc(layout, grid, xy, radius):
    if xy is None:
        return grid
    ry, rx = _box(layout, xy[0] - radius, xy[0] + radius, xy[1] - radius, xy[1] + radius)
    xs, ys = _axes(layout)
    X, Y = np.meshgrid(xs[rx], ys[ry])
    sub = grid[ry, rx]
    sub[(X - xy[0]) ** 2 + (Y - xy[1]) ** 2 <= radius ** 2] = 0
    return grid


def _conn_box(layout, c):
    lo, hi, cc = c["lo"], c["hi"], c["c"]
    if c["o"] == "h":
        return _box(layout, lo - 0.05, hi + 0.05, cc - 0.15, cc + 0.15)
    return _box(layout, cc - 0.15, cc + 0.15, lo - 0.05, hi + 0.05)


def layout_mask(layout, route_conns, start_space):
    """Same grid and component as deonav_core.Layout.mask(route_conns, restrict=True) with another start space,
    written with index slices instead of full-grid boolean tests (C: ~400 ms -> a few ms). The equality with
    Layout.mask is checked by dyn_offline_tests.py (T3)."""
    route_conns = set(route_conns)
    adj = {}
    for cid in route_conns:
        c = layout.conn.get(cid)
        if c:
            adj.setdefault(c["a"], set()).add(c["b"])
            adj.setdefault(c["b"], set()).add(c["a"])
    comp, todo = {start_space}, [start_space]
    while todo:
        s = todo.pop()
        for n in adj.get(s, ()):
            if n not in comp:
                comp.add(n)
                todo.append(n)
    grid = np.full((layout.h, layout.w), 100, np.int8)
    for sid in comp:
        x0, y0, x1, y1 = layout.rect[sid]
        grid[_box(layout, x0 - 0.1, x1 + 0.1, y0 - 0.1, y1 + 0.1)] = 0
    for sid in set(layout.rect) - comp:
        x0, y0, x1, y1 = layout.rect[sid]
        grid[_box(layout, x0 + 0.1, x1 - 0.1, y0 + 0.1, y1 - 0.1, strict=True)] = 100
    for cid, c in layout.conn.items():
        if cid in route_conns or not (c["a"] in comp or c["b"] in comp):
            continue
        grid[_conn_box(layout, c)] = 100
    return grid, comp


def route_mask(layout, conns, start_space, keep_free_xy=None, radius=0.8):
    """Only the spaces reached from start_space through the route's connections are free (deonav_core.Layout.mask
    with another start space); a disc around the robot stays free so that it is never inside a keepout zone."""
    grid, comp = layout_mask(layout, conns, start_space)
    return _free_disc(layout, grid, keep_free_xy, radius), comp


def route_mask_reference(layout, conns, start_space, keep_free_xy=None, radius=0.8):
    """The original (slow) construction through deonav_core.Layout.mask, kept for the equality test."""
    L2 = copy.copy(layout)
    L2.start_space = start_space
    grid, comp = L2.mask(set(conns), restrict=True)
    if keep_free_xy is not None:
        X, Y = _xy(layout)
        grid[(X - keep_free_xy[0]) ** 2 + (Y - keep_free_xy[1]) ** 2 <= radius ** 2] = 0
    return grid, comp


def forbidden_mask(layout, hard, keep_free_xy=None, radius=0.8):
    """Every forbidden space and gate / passage is a keepout zone; everything else is free."""
    grid = np.zeros((layout.h, layout.w), np.int8)
    for e in hard:
        if e in layout.rect and e != layout.start_space:
            x0, y0, x1, y1 = layout.rect[e]
            grid[_box(layout, x0, x1, y0, y1)] = 100
        elif e in layout.conn:
            grid[_conn_box(layout, layout.conn[e])] = 100
    comp = {s for s in layout.rect if s not in hard or s == layout.start_space}
    return _free_disc(layout, grid, keep_free_xy, radius), comp


def obligations_to_limits(obl):
    lim = {}
    for o in obl or []:
        if o.get("action") == "speed_limit" and o.get("value"):
            for sid in o["spaces"]:
                lim[sid] = min(lim.get(sid, 9.0), float(o["value"]))
    return lim


# ------------------------------------------------------------------ systems
class System:
    key = ""
    uses_rules = False
    online = False            # reacts to new information during the drive

    def __init__(self, ctx, layout, scen):
        self.ctx, self.L, self.s = ctx, layout, scen
        self.W = ctx.world
        self.role, self.goal = scen["role"], scen["goal"]
        c = scen["context"]
        self.now, self.day, self.states = c["time"], c["day"], dict(c.get("states") or {})

    def _plan(self, **kw):
        p = dict(system=self.key, pred=None, status=None, goal=None, route=[], conns=[], grid=None, comp=set(),
                 limits={}, explanation=[], decision_ms=None, mask_ms=None, mask_kind=None)
        p.update(kw)
        return p

    def start(self):
        raise NotImplementedError

    def on_change(self, cur_space, xy, belief):
        return None


class FixedRoute(System):
    key = "fixed_route"

    def start(self):
        t0 = time.perf_counter()
        route, length = self.W.plan(self.W.entrance, self.goal, set())
        if not route:
            return self._plan(pred="no_route", status="no_route",
                              decision_ms=round(1000 * (time.perf_counter() - t0), 2),
                              explanation=["no route on the door graph"])
        conns = [n for n in route if n not in self.W.spaces]
        ms = round(1000 * (time.perf_counter() - t0), 2)
        t1 = time.perf_counter()
        grid, comp = route_mask(self.L, conns, self.L.start_space)
        return self._plan(pred="go", status="ok", goal=self.goal, route=route, conns=conns, grid=grid, comp=comp,
                          decision_ms=ms, mask_ms=round(1000 * (time.perf_counter() - t1), 2), mask_kind="route",
                          explanation=["fixed shortest route (no rules)"])


class Nav2Free(System):
    key = "nav2_free"

    def start(self):
        t0 = time.perf_counter()
        grid = np.zeros((self.L.h, self.L.w), np.int8)
        ms = round(1000 * (time.perf_counter() - t0), 2)
        return self._plan(pred="go", status="ok", goal=self.goal, grid=grid, comp=set(self.L.rect), decision_ms=0.0,
                          mask_ms=ms, mask_kind="none", explanation=["goal sent to Nav2, no rules"])


class Nav2Rules(System):
    key = "nav2_rules"
    uses_rules = True

    def start(self):
        t0 = time.perf_counter()
        hard, limits, evac = rules_in_force(self.ctx, self.role, self.now, self.day, self.states)
        if self.goal in hard:
            ms = round(1000 * (time.perf_counter() - t0), 2)
            return self._plan(pred="refuse", status="refused", decision_ms=ms,
                              explanation=[f"goal {self.goal} forbidden at the start: {', '.join(hard[self.goal])}"])
        ms = round(1000 * (time.perf_counter() - t0), 2)
        t1 = time.perf_counter()
        grid, comp = forbidden_mask(self.L, hard)
        self.hard = hard
        return self._plan(pred="go", status="ok", goal=self.goal, grid=grid, comp=comp, limits=limits,
                          decision_ms=ms, mask_ms=round(1000 * (time.perf_counter() - t1), 2), mask_kind="forbidden",
                          explanation=[f"{len(hard)} forbidden places / gates at the start are keepout zones"])


class DeoNav(System):
    key = "deonav"
    uses_rules = True
    online = True

    def start(self):
        item = dict(id=self.s["sid"], text=self.s["instruction"], gold={}, context=self.s["context"])
        parsed = self.s["parse"]          # mock structured output: no LLM call
        t0 = time.perf_counter()
        pred, q = R.deonav_decision(self.ctx, parsed, item, self.role)
        ms = round(1000 * (time.perf_counter() - t0), 2)
        self.avoid = [a for a in (parsed.get("avoid") or []) if a in self.W.xy]
        q = q or {}
        route = q.get("route") or []
        conns = [n for n in route if n not in self.W.spaces]
        goal = route[-1] if (pred == "go" and route) else None
        grid = comp = None
        t1 = time.perf_counter()
        if pred == "go":
            grid, comp = route_mask(self.L, conns, self.L.start_space)
        mask_ms = round(1000 * (time.perf_counter() - t1), 2)
        self.cur = dict(goal=goal, route=route, conns=conns, status=q.get("status"))
        return self._plan(pred=pred, status=q.get("status"), goal=goal, route=route, conns=conns, grid=grid,
                          comp=comp or set(), limits=obligations_to_limits(q.get("obligations")),
                          explanation=q.get("explanation") or [], decision_ms=ms, mask_ms=mask_ms, mask_kind="route")

    def on_change(self, cur_space, xy, belief):
        """belief: dict(time, day, states) = what DeoNav knows now (building context + LiDAR-observed states).
        -> dict(kind = keep | replan | stop, ...) with the new decision."""
        t0 = time.perf_counter()
        q = self.W.query(self.role, self.goal, belief["time"], belief["day"],
                         {k: str(v) for k, v in belief["states"].items()}, self.avoid, start=cur_space)
        rules_ms = round(1000 * (time.perf_counter() - t0), 2)
        st = q["status"]
        out = dict(status=st, rules_ms=rules_ms, explanation=q.get("explanation") or [], start=cur_space)
        if st in ("refused", "infeasible"):
            out.update(kind="stop", pred=R.STATUS_TO_DECISION[st], goal=None, route=[], conns=[], limits={})
        else:
            route = q["route"]
            conns = [n for n in route if n not in self.W.spaces]
            goal = route[-1]
            limits = obligations_to_limits(q.get("obligations"))
            same = goal == self.cur["goal"] and set(conns) <= set(self.cur["conns"])
            if same:
                out.update(kind="keep", pred="evacuate" if st == "evacuate" else "go", goal=goal,
                           route=self.cur["route"], conns=self.cur["conns"], limits=limits)
            else:
                grid, comp = route_mask(self.L, conns, cur_space, keep_free_xy=xy)
                out.update(kind="replan", pred="evacuate" if st == "evacuate" else "go", goal=goal, route=route,
                           conns=conns, grid=grid, comp=comp, limits=limits)
        out["total_ms"] = round(1000 * (time.perf_counter() - t0), 2)    # + new mask
        self.cur = dict(goal=out.get("goal"), route=out.get("route") or [], conns=out.get("conns") or [], status=st)
        return out


CLASSES = {c.key: c for c in (FixedRoute, Nav2Free, Nav2Rules, DeoNav)}


def make(key, ctx, layout, scen):
    return CLASSES[key](ctx, layout, scen)
