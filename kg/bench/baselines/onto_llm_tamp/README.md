# onto_llm: Onto-LLM-TAMP, adapted

Mode column: `llm_only_onto` (the prefix is explained in `../README.md`).

**Paper.** M. Ud Din, J. Rosell, W. Akram, I. Zaplana, M. A. Roa, I. Hussain, "Onto-LLM-TAMP: Knowledge-oriented
Task and Motion Planning using Large Language Models", *Robotics and Autonomous Systems* 200 (2026) 105404,
doi:10.1016/j.robot.2026.105404. Code: github.com/Muhayyuddin/llm-tamp (MIT).

**Original method.** The objects named in the user's sentence are tagged (spaCy), an RDF ontology is queried
with SPARQL (rdflib) for their classes and the rules attached to them, and the result is written as text that
elaborates the prompt; the LLM then generates the symbolic plan, executed by a motion planner.

**Here.**

1. `ontology_reasoner.py`, semantic tagging: the places whose `rdfs:label` shares a specific word with the
   instruction (or whose id is written), in the DeoNav KG (`DeoNav-Data/knowledge/ontology/deonav.ttl` + `DeoNav-Data/knowledge/graphs/env_<X>.ttl`).
2. SPARQL retrieval: classes, room type, access level and zone of those places; super-roles of the authenticated
   role (`dn:subRoleOf+`); the norms that cover those places (`dn:covers`); the norms on corridors, gates,
   passages and transit rooms, and the evacuation norm; the state variables these norms use, with their observed
   value.
3. Textualisation: one line per norm with type, authority, covered places, roles, time windows, state conditions,
   exceptions and text.
4. One LLM call (`system_prompt.md`) with the map, the ontology knowledge (instead of the full rule list of
   `llm_only`), the context and the instruction; the LLM returns decision, goal and route.

**Adaptations to state in the paper.**

* Label matching replaces spaCy noun extraction (deterministic, no extra dependency).
* The reasoner returns facts only; it never evaluates time windows, states, role applicability or conflicts
  (otherwise it would be DeoNav's arbiter). The LLM decides.
* The task is navigation with norms instead of manipulation with placement priorities.

**What it tests.** The ontology as LLM context (`onto_llm`) against the ontology feeding a symbolic arbiter
(`deonav`); and, against `llm_only`, whether ontology-selected knowledge helps the LLM more than the full rules.
