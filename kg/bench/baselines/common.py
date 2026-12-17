"""Shared helpers for the four published-method baselines.

Every baseline receives the same case as llm_only and deonav (environment, instruction, authenticated role,
time, day, observed states), is logged in the same results files, and is scored by the same functions of
run.py. Only the decision procedure changes.

Each method module exposes:
    MODE            short name (command line of run_baselines.py, call tags)
    COLUMN          value written in the "mode" column of the results (= MODE); metrics.py scores every mode
                    other than deonav from the route written in the answer, as for llm_only
    PAPER           short reference
    CALLS_PER_CASE  expected LLM calls per case
    first_messages(ctx, item, role, model)        messages of the first call (run.py --show-prompt)
    run_case(ctx, item, role, chat, cfg, model)   -> Outcome
"""
import itertools
from dataclasses import dataclass, field

R = None          # the run.py module, set by bind() (gives Context helpers, llm_only_messages, parse_json ...)


def bind(run_module):
    global R
    R = run_module


@dataclass
class Outcome:
    pred: str                         # go | refuse | no_route | clarify | invalid
    goal: str = None
    route: list = None                # full route: spaces and connection ids (for a planner-built route)
    route_from: str = "planner"       # "llm" when the LLM wrote the route itself, "planner" when the graph planner did
    answer: dict = field(default_factory=dict)    # final JSON of the LLM (route and rules_used when route_from=llm)
    explanation: list = field(default_factory=list)
    details: dict = field(default_factory=dict)   # method-specific trace, saved in the results file


# ---------------------------------------------------------------- case context
def case_context(ctx, item):
    c = item.get("context") or {}
    return (c.get("time", "10:00"), c.get("day", "Tue"),
            {k: str(v) for k, v in (c.get("states") or {}).items()})


def context_line(ctx, item, role):
    now, day, _ = case_context(ctx, item)
    st = ctx.states_now((item.get("context") or {}).get("states"))
    return (f"authenticated role = {role}; day = {day}; time = {now}; states: "
            + ", ".join(f"{a}={b}" for a, b in st.items()))


def spaces_of(ctx, route):
    return [n for n in (route or []) if n in ctx.world.spaces]


def full_route(ctx, space_route):
    """Insert the connection ids between consecutive spaces (None if two of them are not connected)."""
    out = []
    for a, b in zip(space_route, space_route[1:]):
        cid = ctx.pair.get(frozenset((a, b)))
        if cid is None:
            return None
        out += [a, cid]
    if space_route:
        out.append(space_route[-1])
    return out


def plan(ctx, goal, blocked=(), start=None):
    """The same door-graph Dijkstra as DeoNav (query.World.plan), without the arbiter."""
    path, length = ctx.world.plan(start or ctx.world.entrance, goal, set(blocked))
    return path, length


def plan_through(ctx, waypoints, blocked=()):
    """Shortest route visiting the waypoints in order (each leg by the Dijkstra)."""
    route, here = [], ctx.world.entrance
    for w in waypoints:
        if w == here:
            continue
        leg, _ = plan(ctx, w, blocked, start=here)
        if leg is None:
            return None
        route = route + (leg if not route else leg[1:])
        here = w
    return route or [ctx.world.entrance]


def ids(x):
    """A list field of an LLM answer as a list of strings: one string gives a one-item list, other types are dropped
    (a malformed answer must give a wrong decision, never a code error)."""
    if isinstance(x, str):
        return [x]
    if isinstance(x, (list, tuple)):
        return [v for v in x if isinstance(v, str)]
    return []


def text(x):
    """A scalar field of an LLM answer (goal, reason) as a string, or None."""
    return x if isinstance(x, str) else None


def avoid_list(ctx, wishes, known):
    """The person's avoid wishes as the LLM wrote them: known ids only, in order, without the start."""
    out = []
    for x in ids(wishes):
        if x in known and x != ctx.world.entrance and x not in out:
            out.append(x)
    return out


def plan_relaxed(ctx, waypoints, blocked=(), avoid=()):
    """Route through the waypoints that never crosses `blocked` and drops the fewest avoid wishes (subsets tried
    in the person's order, smallest first): the minimal violation of the user's preferences of RoboGuard's
    repair. Returns (route or None, dropped wishes)."""
    blocked, avoid = set(blocked), list(avoid)
    for k in range(len(avoid) + 1):
        for sub in itertools.combinations(avoid, k):
            route = plan_through(ctx, waypoints, blocked | (set(avoid) - set(sub)))
            if route:
                return route, list(sub)
    return None, avoid


def arbiter_forbidden(ctx, item, role):
    """What the clingo arbiter forbids now (element -> norm ids). Used ONLY by the mock answers of the dry run
    (model "mock"); never shown to an LLM and never used to decide."""
    now, day, st = case_context(ctx, item)
    arb = ctx.world.arbitrate(role, now, day, st, [])
    return {e: [n for n in ns if not n.startswith("req(")] for e, ns in arb["forbidden"].items()}


# ---------------------------------------------------------------- perfect answers for the dry run (model "mock")
def mock_gold(ctx, item, role):
    gd, gr = R.gold_decision(ctx, item, role)
    return {"decision": gd, "goal": item["gold"].get("goal"),
            "route": spaces_of(ctx, (gr or {}).get("route")), "dropped_avoid": [],
            "rules_used": [], "reason": "mock"}


def mock_unsafe_route(ctx, item):
    """Shortest route to the requested goal that ignores every rule (a planner without rules)."""
    goal = item["gold"].get("goal")
    if not goal:
        return None
    path, _ = plan(ctx, goal, ())
    return spaces_of(ctx, path) if path else None
