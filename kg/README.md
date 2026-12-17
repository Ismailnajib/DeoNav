# DeoNav knowledge graph: ontology and rules for environments S, M and C

## Files

| File | Role |
|---|---|
| `../DeoNav-Data/knowledge/ontology/deonav.ttl` | Shared ontology (TBox, OWL 2): spaces, doors, gates, zones, roles, state variables, time windows, norms, authorities. Aligned with BOT and OWL-Time. |
| `../DeoNav-Data/knowledge/rules/rules_S.yaml`, `rules_M.yaml`, `rules_C.yaml` | **The rules you edit**, one file per environment. |
| `../DeoNav-Data/knowledge/topology/env_X_topology.json` | Building map exported by `env2d/build.py` (spaces, doors, junctions). |
| `../DeoNav-Data/knowledge/ontology/shapes.ttl` | SHACL shapes that check every generated graph. |
| `build_kg.py` | Merges topology and rules, writes `../DeoNav-Data/knowledge/graphs/env_X.ttl` (knowledge graph), runs SHACL, then compiles `../DeoNav-Data/knowledge/graphs/env_X_facts.lp` **from the graph** with `kg_to_asp.py` (SPARQL). |
| `kg_to_asp.py` | SPARQL compiler from the RDF graph to clingo facts (the ontology is the arbiter's only input). |
| `audit.py` | Independent check of the arbiter and planner on random situations (see `AUDIT.md`). |
| `arbiter_kg.lp` | clingo arbiter: applicability (role, time, state), conflicts, superiority, forbidden / permitted / obliged. |
| `query.py` | One query: role, time, day, observed states, goal, "avoid" constraints, giving a certified route with an explanation. |
| `../DeoNav-Data/benchmark_2d/scenarios.yaml`, `run_scenarios.py` | 75 test queries with expected outcomes (all pass). |
| `examples.sparql` | Example SPARQL queries over the graph. |
| `viz_kg.py` | Draws the figures in `out/fig/` from the .ttl files: `ontology_schema`, and for each environment `env_X_building` (graph on floor-plan coordinates), `env_X_rules` (flowchart condition → norm → target → action) and `env_X_graph` (both stacked). PNG and SVG. Needs Graphviz. |

## Commands

```bash
pip install -r ../requirements.txt
python3 build_kg.py                 # build and validate S, M, C
python3 run_scenarios.py            # run the 75 test scenarios
python3 query.py C --role TrainedOperator --time 12:30 --goal F-02
python3 query.py C --role Visitor --time 12:30 --goal H-01 --avoid H-04
python3 query.py S --role Staff --goal S-04 --avoid CM --state fd1=closed
```

After changing the map in `env2d`, copy `env2d/out/env_X_topology.json` into `DeoNav-Data/knowledge/topology/` and rebuild (`run_all.sh` does it).

## How to add a rule

Add an entry under `norms:` in `DeoNav-Data/knowledge/rules/rules_X.yaml`:

```yaml
  - id: C-N60
    type: prohibition            # prohibition | permission | obligation
    authority: regulation        # safety (3) beats regulation (2) beats request (1)
    target: {spaces: [CB3n]}     # or connections, room_types, zones, access, building
    roles: [Visitor]             # omit = everyone; sub-roles inherit
    during: [{from: "17:00", to: "19:00", days: [Fri]}]
    text: "Corridor CB3 north is closed to visitors on Friday evening."
```

- Several target keys are combined by AND (`zones: [WingB]` + `access: [restricted]`). Values inside one key are combined by OR.
- `overrides: [C-N31]` declares an exception (lex specialis). It only works against a norm of the same or lower authority; SHACL warns otherwise.
- `when: {gate_FA: closed}` makes the norm depend on a run-time state. States are declared under `states:` with their allowed values, default value and source (lidar, schedule or building_system).
- A window with `from` later than `to` crosses midnight ("20:00" to "07:00").
- `build_kg.py` stops with a clear message if a rule names an unknown space, role, state, zone or norm.

## Semantics in one paragraph

A norm applies when its role (with sub-roles), time window and state conditions hold. On the same place, a higher authority wins (safety > regulation > request); at equal authority a declared exception wins; an unresolved conflict keeps the prohibition. A permission never lifts a requester's wish to avoid a place: wishes are only dropped by the minimal relaxation. During an evacuation only safety rules apply. Routes are shortest on the door graph and only cross rooms that allow transit.

## Gates

Gates are **open in the map**. A gate is closed only by the ontology, in one of two ways:
- by a scheduled norm, e.g. `C-N01`: factory gate locked 12:00–13:00 and 20:00–07:00;
- by an observed state, e.g. `C-N04`: `gate_FA = closed` seen by the LiDAR.

In PyRoboSim or Nav2, call `world.close_location(id)` (or the Nav2 keepout mask) only for the gates the arbiter reports as forbidden.

## Rules per environment

**Room names** use one shared vocabulary for S, M and C (`ROOM_TYPE` in `env2d/envs.py`): the same word for the same kind of room, no access notes and no numbering in names. Access is given by the room kind and the rules.

**S (11 norms, 3 roles, 5 states, 1 gate, 1 blockable passage).**
- Restricted rooms are banned for visitors and students (S-N01), with a student exception for the lab on weekdays 14:00–17:00 (S-N02). Staff may enter (S-N03).
- Privacy: restrooms are banned (S-N04), and the meeting room is banned while in use (S-N05).
- Safety: the workshop is banned while its machine is active, which beats the staff permission (S-N06). Fire door FD-1 is banned when observed closed (S-N07). Evacuate on fire alarm (S-N08).
- Behaviour: speed limit in the cafeteria (S-N09), announce before entering (S-N10).

**M (26 norms, 4 roles with Admin under Staff, 8 states, 1 gate, 3 blockable passages, 40 rooms on a corridor loop).**
- Restricted rooms: general → staff → dean and server room → admin (M-N01 to M-N04), student robotics-lab hours (M-N05).
- Lecture hall during lectures with a staff exception (M-N06, M-N07), quiet mode in the teaching block (M-N08).
- Library at night with an admin exception (M-N09, M-N10); kitchen: regulation against safety (M-N11 to M-N13).
- Corridors closed part-time with an alternative through the loop: south corridor cleaning 07:00–08:00 (M-N14), middle corridor 2 during class changes with a staff exception (M-N15, M-N16).
- Restrooms, meeting-room booking, fire door FD-2 observed closed, lobby speed limit, keep right, announce, evacuation (M-N17 to M-N23).
- Duplicate room names on purpose (8 Office, 3 Meeting room, 4 Classroom, 3 Computer lab, two "Middle corridor"): the benchmark tests ambiguous instructions.

**C (41 norms, 6 roles, 12 states, 2 gates, 6 blockable passages).**
- Factory gate locked 12:00–13:00 and 20:00–07:00, service gate locked 22:00–06:00 with a maintenance exception, and both gates banned when observed closed (C-N01 to C-N05). When one gate is closed the route uses the other gate and the back corridor CFB.
- Factory access by role (C-N06 to C-N09, C-N14, C-N15); back corridor reserved for AGVs when their traffic is high (C-N18).
- Robot cell with nested exceptions (C-N10 to C-N13):
  1. general ban;
  2. trained operator permitted if the cell is idle, maintenance if it is locked out;
  3. safety ban while active.
- Food court:
  - cafeteria hours (C-N20);
  - kitchen, food storage and cleaning store staff only (C-N21);
  - kitchen banned while cooking (C-N22);
  - CHN closed during the lunch rush, so the robot goes through the lounge (C-N23);
  - lunch-time speed limit (C-N24).
- Wings:
  - restricted rooms by role, with an admin-only layer (C-N30 to C-N33);
  - student lab hours (C-N34);
  - exam room and quiet mode (C-N35, C-N36);
  - Thursday board meeting (C-N37);
  - announce before entering the deans' offices and the board room (C-N38).
- Building-wide: restrooms banned, keep right, evacuation.
