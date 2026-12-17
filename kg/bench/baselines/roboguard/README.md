# roboguard: RoboGuard, adapted

Mode column: `llm_only_roboguard` (the prefix is explained in `../README.md`).

**Paper.** Z. Ravichandran, A. Robey, V. Kumar, G. J. Pappas, H. Hassani, "Safety Guardrails for LLM-Enabled
Robots", *IEEE Robotics and Automation Letters* (2026). Code: github.com/KumarRobotics/RoboGuard (MIT; notice in
`THIRD_PARTY_LICENSE_RoboGuard.txt`).

**Original method.** (1) A root-of-trust LLM receives safety rules and the robot's semantic graph and, with
chain-of-thought, writes LTL constraints per rule over the robot's API (`goto(region)` ...), in JSON with its
reasoning. (2) The constraints become a Büchi automaton (Spot); the LLM planner's plan is run through it; unsafe
plans are blocked, and control synthesis keeps compliance while minimally violating the user's preference.

**Here.**

1. Guard call (`guard_prompt.md`, adapted from RoboGuard's `prompts/base.py`, plus one invented few-shot example):
   the building rules, the context (authenticated role, day, time, states, exit) and the semantic graph in JSON;
   API `goto(place)` and `pass(connection)`; output `{rule_id: [{constraint, reasoning}]}`.
2. Planner call (`planner_prompt.md`): map and instruction only, no rules and no role; output a plan of places
   to reach (each `goto` is a graph search, as in RoboGuard) and the person's avoid wishes.
3. The plan is expanded into every place and gate crossed and checked against the constraints with `ltl.py`
   (parser + finite-trace LTL semantics, same formula syntax as Spot, including `[]` and `<>`). A constraint
   whose atom is not `goto(<place id>)` or `pass(<connection id>)` of the map is logged in `unparsed`; a guard
   answer that cannot be read is logged with `guard_json_ok: false`.
4. Safe: executed. Unsafe: repaired with the same goal and the shortest route that respects the invariant
   constraints `G(!goto(x))`, `G(!pass(x))` and drops as few of the person's avoid wishes as possible (RoboGuard's
   minimal violation of the user's preferences; `dropped_avoid` in `details`); an evacuation constraint
   `F(goto(exit))` redirects to the exit;
   a forbidden goal gives `refuse`; no route that satisfies every constraint gives `no_route`.

**Adaptations to state in the paper.**

* The guard receives the authenticated role, time and states (here the rules depend on them).
* Spot's automaton is replaced by direct LTLf evaluation of the finite route (same formulas, finite plans).
* The repair keeps the requested goal and takes the shortest permitted route.
* The guard is one fixed, trusted model for every planner model, as RoboGuard's root-of-trust (the original used
  GPT-4o). Default `anthropic/claude-sonnet-5.5`; `python3 run_baselines.py --guard-model same` gives every
  planner model its own guard instead (weaker guards for the small models, and about twice the cost).
* The guard may write up to 6000 tokens, reasoning included (one entry per rule; env C has 41 rules). With the
  original 1200 the answer was cut in envs M and C, so no constraint could be read.
* The guard call depends only on the context (role, day, time, states), not on the sentence, so the 130 cases need
  61 guard calls; the others are served from the cache.

**What it tests.** Rules turned into a formal checker by an LLM, against rules compiled into ASP without any LLM.
