"""onto_llm: ontology-augmented prompting, adapted from Onto-LLM-TAMP (Ud Din et al., RAS 2026).

Pipeline (one LLM call per case):
    instruction --(semantic tagging + SPARQL on the DeoNav KG)--> ontology knowledge text
    ontology knowledge + map + context --(LLM)--> decision, goal, route   (the LLM writes the symbolic plan)
    route --(PyRoboSim A*, in metrics.py)--> execution

Difference with llm_only: the prompt carries the ontology facts selected for this request instead of the full
list of building rules. Difference with DeoNav: the LLM, not the arbiter, decides what is allowed, and it sees
the authenticated role.
"""
from pathlib import Path

from .. import common as C
from .ontology_reasoner import OntologyReasoner

MODE = "onto_llm"
COLUMN = MODE                       # value of the "mode" column of the results
PAPER = "Onto-LLM-TAMP (Ud Din et al., Robotics and Autonomous Systems 200, 2026)"
CALLS_PER_CASE = 1
HERE = Path(__file__).resolve().parent
_reasoners = {}


def reasoner(key):
    if key not in _reasoners:
        _reasoners[key] = OntologyReasoner(key)
    return _reasoners[key]


def first_messages(ctx, item, role, model, trace=None):
    _, _, observed = C.case_context(ctx, item)
    observed = ctx.states_now(observed)
    knowledge, tr = reasoner(ctx.key).elaborate(item["text"], role, ctx.world.spaces, observed)
    if trace is not None:
        trace.update(tr)
    transit = ", ".join(ctx.rules.get("transit", [])) or "none"
    static = (f"PLACES:\n{ctx.places_block(with_access=True)}\n\nCONNECTIONS:\n{ctx.connections_block()}\n\n"
              f"TRANSIT: {transit}\n\n")
    dynamic = (f"ONTOLOGY KNOWLEDGE:\n{knowledge}\n\nCONTEXT: {C.context_line(ctx, item, role)}\n\n"
               f"START: {ctx.world.entrance}\n\nINSTRUCTION: \"{item['text']}\"")
    return [{"role": "system", "content": (HERE / "system_prompt.md").read_text()},
            {"role": "user", "content": C.R._user(static, dynamic, model)}]


def run_case(ctx, item, role, chat, cfg, model):
    trace = {}
    msgs = first_messages(ctx, item, role, model, trace)
    resp = chat(msgs, C.mock_gold(ctx, item, role), cfg.get("max_tokens_baseline", 400), MODE)
    ans = C.R.parse_json(resp["content"]) or {}
    return C.Outcome(pred=ans.get("decision", "invalid"), goal=C.text(ans.get("goal")), route_from="llm", answer=ans,
                     explanation=C.ids(ans.get("rules_used")) + [C.text(ans.get("reason")) or ""],
                     details=dict(ontology=trace))
