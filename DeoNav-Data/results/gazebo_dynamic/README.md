# DeoNav in Gazebo: dynamic scenarios and four systems

This folder holds every result of the dynamic Gazebo / ROS 2 extension of DeoNav. Nothing in `kg/`, `env2d/` or the earlier
Gazebo results (`../DeoNav-Data/results/gazebo_phase1/`) is changed. A backup of kg/, env2d/ and the Gazebo sources was taken before this work
(`ontology-llm/backups/2026-12-03_before_gazebo_dynamic/`), with a per-file checksum list; the offline tests (T8) check
that kg/ and env2d/ are still byte-identical to it.

## Audit (3 December 2026)

Reused without change:

| part | where | used for |
|---|---|---|
| OWL 2 knowledge graph, compiled ASP facts, clingo arbiter, door-graph planner | `kg/query.py` (`World.arbitrate`, `World.plan`, `World.query(..., start=...)`) | every decision and replanning of DeoNav; the rule snapshot of "Nav2 + fixed rules"; the expected outcomes |
| benchmark context, DeoNav decision from a parse | `kg/bench/run.py` (`Context`, `deonav_decision`, `STATUS_TO_DECISION`) | DeoNav's first decision (with a mock parse) |
| metric definitions | `kg/bench/metrics.py`, `kg/bench/METRICS.md` | same formulas in `scripts/dyn_metrics.py` (SR, SPL, FAR, FRR, wall / obstacle clearance, Wilson intervals) |
| worlds, maps, gate and passage models, rover, Nav2 configuration | `src/deonav_gazebo/` | unchanged |
| layout, keepout route mask, footprint, Gazebo services, ground truth, speed limits | `scripts/deonav_core.py`, `scripts/deonav_run.py` | imported, not modified |

What was missing and is added (new files only, `src/deonav_gazebo/scripts/dyn_*.py`):

| missing | added |
|---|---|
| the four systems to compare | `dyn_systems.py`: Fixed route, Nav2 (no rules), Nav2 + fixed rules, DeoNav (online) |
| events during the drive | `dyn_scenarios.py` (D1 to D5, generated from the KG) and `dyn_run.py` (objects spawned near the robot, building clock and states published) |
| LiDAR to knowledge-graph link | `dyn_lidar.py`: returns inside the opening of a known gate / passage -> state `blocked` / `closed` |
| re-arbitration, replanning, safe stop while moving | `DeoNav.on_change` (`World.query(start=current space)`) + new keepout mask and goal, or Nav2 goal cancelled |
| time-dependent scoring, SPL, FAR, FRR, split clearances, latencies | `dyn_metrics.py` |
| tests without ROS, API or network | `dyn_offline_tests.py` |
| summaries and plots | `dyn_report.py` |

## The four systems

| system | rules | during the drive |
|---|---|---|
| Fixed route | none: one shortest door-graph route per destination, computed once (not role-aware) | Nav2 may only use that route's spaces; if it is blocked Nav2 fails and the robot stops |
| Nav2 (no rules) | none: the goal is sent to Nav2 on the free map | Nav2 replans around what the LiDAR sees, through any door or room |
| Nav2 + fixed rules | arbiter evaluated once at the start: forbidden places / gates are keepout zones, forbidden goal refused, speed limits of the start | Nav2 replans inside that fixed mask; the rules are never updated |
| DeoNav | KG + clingo arbiter + certified route mask + obligations | LiDAR monitor -> KG state; building clock / states received; re-arbitration from the current space -> new route mask, or safe stop with the explanation |

No LLM is called: DeoNav's parser is replaced by a deterministic mock structured output (`{"status": "ok", "goal": G, "avoid": []}`)
stored in each scenario. The rest of the DeoNav pipeline is the original code.

## Scenarios

| type | meaning | expected outcome |
|---|---|---|
| D1 | no obstacle (control) | go |
| D2 | a passage of the route becomes blocked; the shortest physical detour is permitted | go, by the detour |
| D3-a | same; the shortest physical detour crosses a forbidden area, a longer permitted one exists | go, by the permitted detour |
| D3-b | same; the physical detour crosses a forbidden area, no permitted detour | safe stop (no_route) |
| D4 | same; there is no detour at all | safe stop (no_route) |
| D5 | an authorization rule changes during the drive (time window opens, building state changes) | reroute / stop / refuse / evacuate, by the arbiter |

The expected outcome is the arbiter at the event, from the space where the event is triggered (the replanning test of
`kg/bench/metrics.py`). Counts per environment are in `scenarios/` and printed by `dyn_scenarios.py`; S has no D3 / D4 case and
M no D3-b / D4 case: they are reported as not applicable, not invented.

## Pilot (Complex environment)

`pilot_C/PILOT_REPORT.md`: 7 scenarios x 4 systems, 28 runs, all completed. After the pilot, DeoNav's keepout mask
construction was replaced by an equivalent one (same cells, checked by offline test T3) that is about 200 times faster,
and the mask is published as bytes. This removes most of the replanning delay measured in the pilot; the decision logic
is unchanged. `pilot_C_latency_check/` repeats DeoNav's 7 pilot runs with this change.

Safeguards of the runner, added after the pilot:

- Objects are placed and removed through one persistent Gazebo transport node. A `gz service` process per call
  sometimes hung for 5 to 9 s.
- Every placement is checked. A run whose object is not placed, or is placed less than 1.5 m from the robot, is
  `EVENT_FAILED`: it is kept in `runs.csv` with the reason, but not scored, and counted in the summaries.
- Nothing is overwritten: re-runs get their own trajectory file, `scenarios.json` is merged, and the first scoring
  (`runs_before_rescore.csv`) is kept on every re-score.

## Folders

- `scenarios/`: all generated scenarios per environment (JSON)
- `offline_tests/`: reports of `dyn_offline_tests.py`
- `<tag>/`: one Gazebo session (e.g. `pilot_C/`): `runs.csv`, `traj/*.json`, summaries, figures
- `pilot_C_INVALID_stale_speed_limit/`: discarded first pilot attempt (stale 0.25 m/s limit), kept with a note
- `smoke/`: development runs, not results
- `logs/`: simulation and runner logs

The full benchmark (all environments, all scenario types, repeated runs) is not started without the maintainers' approval.
