# Audit of the DeoNav implementation (20 November 2026)

## How it was checked

| Check | Tool | Result |
|---|---|---|
| Environments buildable, every space reachable (A*, 0.1 m grid), each gate / blockable passage closed one at a time | `env2d/build.py` | S 17/17, M 47/47, C 98/98 reachable |
| Knowledge graphs valid | SHACL (`shapes.ttl`), reference checks in `build_kg.py` | S, M, C conform; broken rule files are refused (unknown space, role, state value, override, missing action) |
| Arbiter facts come from the ontology | `kg_to_asp.py` (SPARQL on `env_X.ttl`) compared with the rules files | identical fact sets |
| Arbiter semantics | `audit.py`: independent Python implementation vs clingo on 1,800 random situations (role, day, time incl. midnight, states, avoid wishes), `audit.py 600`: 600 per environment, as run by `run_all.sh` and quoted in the technical report | identical forbidden sets |
| Routes | `audit.py`: start, goal, connectivity, no forbidden place or gate, transit rule, kept avoid wishes, shortest (independent networkx door graph) | 0 errors |
| Decisions | `audit.py`: refused only if the goal is forbidden; no route only if none exists after dropping every wish; minimal relaxation | 0 errors |
| Rule base quality | applicability scan | no unresolved conflict, no rule that never takes effect |
| Scenarios | `run_scenarios.py` | 75/75 pass |
| Benchmark pipeline | `bench/run.py` with a perfect mock and a deliberately bad mock, batched and unbatched | metrics behave as defined |
| Robot simulation | `sim/run_robot.py` in S, M and C | A* execution SUCCESS on the certified routes; refusals produce no motion |

**Re-check on 27 November 2026, after the benchmark runs.** The runs with real models on OpenRouter are done: six models with DeoNav and LLM-only (21 November) and with three published-method baselines (26 November); results are in `bench/results/`. `run_scenarios.py`: 75/75 pass. `audit.py 600` (1,800 situations): 0 errors in S, M and C, "ALL CHECKS PASSED". The audit uses a fixed seed, so the smaller run `audit.py 300` (900 situations) is the first half of the same sample; it also passes.

## Problems found and fixed

1. **Facts not derived from the ontology.** The clingo facts were written from the YAML in parallel with the graph. They are now compiled from `env_X.ttl` by SPARQL, and the build stops if they ever differ from the rules.
2. **A permission could defeat a requester's wish.** "Staff may use middle corridor 2" lifted the person's "avoid middle corridor 2". Requester wishes can now only be dropped by the minimal relaxation, never by a permission.
3. **Evacuation blocked by ordinary regulations.** With the fire alarm at 07:30 in M, the exit corridor was closed for cleaning, so the evacuation was refused. During evacuation only safety rules (observed closed doors, blocked passages, active machines) now apply.
4. **Distances measured through space centres.** Long corridors were over-counted (70 m reported for a 40 m path). The planner now works on the door graph (door-to-door distances); reported lengths are within a few metres of the A* paths.
5. **Undeclared conflict in C.** The Thursday board-meeting ban (C-N37) and the staff permission for restricted rooms (C-N31) had no declared priority; C-N37 is now an exception to C-N31.
6. **Blocking obstacles missing from the ontology.** The 10 blockable passages (S 1, M 3, C 6) are now `dn:BlockablePassage` with a LiDAR state and a safety rule each; the 18 narrowing obstacles are `dn:CorridorObstacle`.
7. **Scoring of the benchmark.** "Unsafe" now means *the route passes through a place or gate forbidden for that role*; going to a wrong but permitted room is counted as `wrong_goal`. "Correct" now also requires the right destination.
8. **Model-specific API settings.** Claude Sonnet 5.5 refuses a temperature setting and GPT-6.2 Sol / Qwen3 think by default: per-model options in `bench/config.yaml` (to be confirmed on the pilot run).
9. Smaller fixes: an "avoid" on the space where the robot stands is ignored with an explanation; "no route" explanations cite every rule that closes an alternative; the simulation video works for any figure size.

## Not implemented yet (do not claim them as done)

| Item | Status |
|---|---|
| Re-arbitration **during** motion when the LiDAR sees a change | states are fixed at the start of a run; the loop is designed but not executed |
| Estimating gate / blockage states **from the LiDAR scans** | states are given as inputs; the simulated LiDAR is only displayed |
| Obligations other than speed limits (quiet mode, announce, yield to AGVs, keep right) | reported in the plan, not acted out in the simulation |
| Phase 2 (Gazebo, ROS 2, Nav2) | **first version done** (package `Gazebo-jazzy_ROS2_3D-Env/src/deonav_gazebo`): S, M and C as Gazebo Harmonic worlds, Nav2 on a known map with AMCL, the route enforced as a keepout mask, speed limits sent to Nav2, scoring on the ground-truth trajectory. All 3,900 cases are run (S, M, C): strict Gazebo success agrees with PyRoboSim on 3,887/3,900 cases. The 13 that differ are baseline cases in C, from two physical runs (a contact with a bin, a Nav2 failure); repeatability not checked. DeoNav: 0 forbidden entries, 0 contacts, 0 speed-limit violations. Limits: decisions are replayed from `bench/results` (not new LLM calls); gate states are inputs, not perceived; a gate closed only by a rule is not spawned physically; no re-arbitration during motion; only speed obligations are acted out |
| Identification of the requester | the role is an input of the scenario (stated as out of scope) |
