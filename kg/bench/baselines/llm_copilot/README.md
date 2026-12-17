# moma_llm: MoMa-LLM, adapted

Mode column: `llm_only_moma` (the prefix is explained in `../README.md`).

**Paper.** D. Honerkamp, M. Büchner, F. Despinoy, T. Welschehold, A. Valada, "Language-Grounded Dynamic Scene
Graphs for Interactive Object Search with Mobile Manipulation", *IEEE Robotics and Automation Letters* (2024),
doi:10.1109/LRA.2024.3441495. Code: github.com/robot-learning-freiburg/MoMa-LLM, **proprietary licence (Toyota
Motor Europe): not reused.** Everything here is written from the paper.

**Second source, for the passage judgement.** F. Xie, J. Zhang, S. Schwertfeger, "Intelligent LiDAR Navigation:
Leveraging External Information and Semantic Maps with LLM as Copilot", IEEE/RSJ IROS 2025, arXiv:2409.08493
(code github.com/xiexiexiaoxiexie/Intelligent-LiDAR-Navigation-LLM-as-Copilot, no licence: not reused). Its LLM
evaluates the passages of an osmAG area graph before path planning; MoMa-LLM has no norms, so the `blocked`
output below follows this paper. Cite both.

**Original method (MoMa-LLM).** A hierarchical scene graph (rooms, objects, a navigational Voronoi graph) is built
while exploring; the task-relevant part is encoded as compact structured language (current room, rooms and their
contents, closed doors, distances, previous actions); the LLM picks the next high-level action and a planner
navigates.

**Here.**

1. `scene_graph.py`: the known building graph encoded the same way: corridors, the rooms that open on each
   corridor with their door and access level, the passages and gates between corridors, distances from the
   robot, and which doors, gates and rooms have an observed state. The graph carries the state **names** only;
   their current values are given once, in CONTEXT (a default value in the graph would contradict the current one).
2. One LLM call (`system_prompt.md`) with the graph, the building rules, the context and the instruction. The LLM
   returns decision, goal, `blocked` (places and gates the robot must not use now) and `avoid` (the person's
   wishes).
3. DeoNav's door-graph Dijkstra (`query.World.plan`, without the arbiter) computes the route to the goal without
   the blocked elements and without the avoided ones; when they cannot all be avoided, as few avoid wishes as
   possible are dropped (`dropped_avoid` in `details`). A destination that the LLM itself put in
   `blocked` gives `refuse`; no route left gives `no_route`.

**Adaptations to state in the paper.**

* Known building, no exploration (the graph is complete); one decision per instruction instead of an action loop.
* The LLM also judges the rules over the graph (which elements are unusable now), as the LLM of LiDAR Copilot
  judges passages: MoMa-LLM had no norms.

**What it tests.** The LLM reasoning over the building graph to apply the rules, against the ASP arbiter doing it
over the knowledge graph, with the same planner building the route in both.
