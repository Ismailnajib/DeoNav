"""llm_copilot: the LLM as navigation copilot, adapted from LiDAR Copilot (Xie et al., IROS 2025), with the graph
encoding of MoMa-LLM (Honerkamp et al., IEEE RA-L 2024).

Pipeline (one LLM call per case):
    building graph --(structured language encoding, scene_graph.py)--> text
    text + rules + context + instruction --(LLM)--> decision, goal, blocked elements, avoid wishes
    goal + blocked --(DeoNav door-graph Dijkstra, no arbiter)--> route --(PyRoboSim A*)--> execution

As in MoMa-LLM, the LLM chooses the high-level target over a structured encoding of the scene graph and the
planner handles navigation. MoMa-LLM has no norms: the LLM's judgement of which passages and places are unusable
now, given to the planner as blocked elements, follows LiDAR Copilot (Xie, Zhang, Schwertfeger, IROS 2025), whose
LLM evaluates the passages of an osmAG area graph before path planning. Cite both.
Difference with DeoNav: the LLM, not the arbiter, decides what is forbidden, and it sees the authenticated role.
"""
from pathlib import Path

from .. import common as C
from .scene_graph import encode

MODE = "llm_copilot"
COLUMN = MODE                       # value of the "mode" column of the results
PAPER = ("LiDAR Copilot (Xie et al., IROS 2025), graph encoding of MoMa-LLM "
         "(Honerkamp et al., IEEE Robotics and Automation Letters, 2024)")
CALLS_PER_CASE = 1
HERE = Path(__file__).resolve().parent


def first_messages(ctx, item, role, model):
    # the graph is static (cacheable) and carries no state value; the current values are only in CONTEXT
    static = f"BUILDING GRAPH:\n{encode(ctx)}\n\nRULES:\n{ctx.rules_block()}\n\n"
    dynamic = (f"CONTEXT: {C.context_line(ctx, item, role)}\n\n"
               f"TASK: \"{item['text']}\"")
    return [{"role": "system", "content": (HERE / "system_prompt.md").read_text()},
            {"role": "user", "content": C.R._user(static, dynamic, model)}]


def run_case(ctx, item, role, chat, cfg, model):
    gd, _ = C.R.gold_decision(ctx, item, role)
    mock = {"decision": gd, "goal": item["gold"].get("goal"),
            "blocked": sorted(C.arbiter_forbidden(ctx, item, role)), "avoid": item["gold"].get("avoid", []),
            "rules_used": [], "reason": "mock"}
    resp = chat(first_messages(ctx, item, role, model), mock, cfg.get("max_tokens_baseline", 400), MODE)
    ans = C.R.parse_json(resp["content"]) or {}
    pred, goal = ans.get("decision", "invalid"), C.text(ans.get("goal"))
    known = ctx.world.spaces | set(ctx.world.conn_spaces)
    blocked = {x for x in C.ids(ans.get("blocked")) if x in known} - {ctx.world.entrance}
    avoid = C.avoid_list(ctx, ans.get("avoid"), known)
    expl = C.ids(ans.get("rules_used")) + [C.text(ans.get("reason")) or ""]
    route, dropped = None, []
    if pred == "go":
        if goal not in ctx.world.spaces:
            pred = "clarify"
        elif goal in blocked:
            pred = "refuse"                       # the LLM itself marked the destination as unusable now
            expl.append("the destination is among the blocked elements")
        else:
            # avoid wishes that cannot all be kept: drop as few as possible (not all of them)
            route, dropped = C.plan_relaxed(ctx, [goal], blocked, avoid)
            if route is None:
                pred = "no_route"                 # the planner found no way through what the LLM left open
                expl.append("planner: no route avoiding the blocked elements")
    return C.Outcome(pred=pred, goal=goal, route=route, route_from="planner", answer=ans, explanation=expl,
                     details=dict(blocked=sorted(blocked), avoid=avoid, dropped_avoid=dropped))
