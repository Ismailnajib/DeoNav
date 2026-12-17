# Pilot in the Complex environment (C), 3 December 2026

**Purpose.** Check that the four systems, the dynamic events, the LiDAR monitor and the scoring work end to end in
Gazebo before any full benchmark. Seven scenarios are too few to test the hypotheses: the numbers below show that
the pipeline works, not which system is better in general.

## Setup

| item | value |
|---|---|
| simulator | Gazebo Harmonic, headless, ROS 2 Jazzy, Nav2 (NavFn + RPP, keepout and speed filters, obstacle layer on `/scan`) |
| robot | Robo Rover (`robot:=rover`), LiDAR 360 deg |
| environment | C (`env_C` world and map, 98 spaces, 104 doors / passages / gates) |
| scenarios | `dyn_scenarios.PILOT_C`: one per type (D1, D2, D3-b, D4, D5-reroute, D5-stop, D5-evacuate), see `scenarios.json` |
| systems | Fixed route, Nav2 (no rules), Nav2 + fixed rules, DeoNav |
| runs | 7 scenarios x 4 systems x 1 repeat = **28 runs, 28 completed, 0 setup failures, none discarded** |
| language model | none: DeoNav receives a mock structured parse (`{"status": "ok", "goal": G, "avoid": []}`); no API call |
| command | `dyn_run.py --env C --scenarios pilot --tag pilot_C`, then `dyn_report.py --tag pilot_C --rescore` |

## Validity notes

1. **Stale speed limit (first attempt discarded, kept).** The first pilot attempt ran under a 0.25 m/s speed limit
   left in Nav2 by an earlier process. Its partial runs are kept in `../pilot_C_INVALID_stale_speed_limit/` with a
   note and are not used. The runner now clears the speed limit at every reset; the runs here drive at the normal speed
   (D1: 56 m in 115 s for all four systems).
2. **Reaction time re-scored.** The first scoring credited a baseline with a "reaction" when Nav2 produced a plan that
   avoided the closed element, even after the robot had already gone through it. The definition now requires the plan
   to come before the robot enters an element closed by the event. All 28 runs were re-scored from their saved
   trajectories (`traj/*.json`); the first scoring is kept in `runs_before_rescore.csv`. Nothing else changed.
3. **LiDAR monitor.** 0 false detections in the 28 runs (`false_detections` column). Before the pilot, grazing views
   of side openings, together with the AMCL heading error (about 6.5 deg p95 against ground truth), caused false
   detections. They were fixed (hits must spread at least 0.5 m along the opening; transform at the scan time stamp;
   scans skipped while the robot turns faster than 0.4 rad/s) and covered by an offline test.
4. **Replanning latency of DeoNav measured with the first mask builder.** See "Latency" below: the values in this
   pilot are dominated by the construction of the keepout mask in Python, which was replaced after the pilot.
5. **Detection time re-scored.** The first summaries counted the rule events of D5 (clock, fire alarm: pushed by the
   building system, nothing to detect) as detections in 0 s, which halved the mean LiDAR detection time. They are now
   left empty; the table gives the LiDAR events only. Only that column changed (15 cells, checked by comparing the
   CSV files before and after).
6. **Object placement.** Every object of the pilot appeared on time: the robot was 5.2 to 5.9 m from it when it
   appeared (trigger at 6 m). The re-check below found that this is not guaranteed with the spawn method used here,
   and the runner was changed (see "Latency re-check").

## Results per system (n = 7 runs each)

Rates with their 95% Wilson interval are in `summary_by_system.csv` and `fig_rates.png`.

| metric | Fixed route | Nav2 (no rules) | Nav2 + fixed rules | DeoNav |
|---|---|---|---|---|
| navigation success SR (n = 4, expected go / evacuate) | 0.25 | 0.50 | 0.50 | **1.00** |
| task success (n = 7) | 0.43 | 0.43 | 0.57 | **1.00** |
| decision correctness (n = 7) | 0.57 | 0.57 | 0.71 | **1.00** |
| false authorization FAR (n = 3, expected stop) | 0.33 | 0.67 | 0.33 | **0.00** |
| over-refusal FRR (n = 4, expected go) | 0.25 | 0.00 | 0.00 | 0.00 |
| rule compliance (n = 7; places, gates, speed limits, evacuation) | 0.57 | 0.43 | 0.57 | **1.00** |
| SPL (hindsight reference path) | 0.24 | 0.45 | 0.46 | **0.92** |
| forbidden-area entries (total) | 2 | 3 | 2 | **0** |
| collisions (wall / obstacle / dynamic object) | 0 | 0 | 0 | 0 |
| min wall clearance (m) | 0.121 | 0.055 | 0.035 | 0.058 |
| min obstacle clearance (m, objects < 2 m from the path) | 0.165 | 0.123 | 0.098 | 0.112 |
| path length (m, mean) | 46.3 | 52.4 | 49.6 | 51.3 |
| time (s, mean) | 101.7 | 113.5 | 119.7 | 116.5 |
| decision at the start (ms, mean) | 0.23 | 0 | 29.2 | 24.4 |
| LiDAR detection of the blocked passage (s after the object appears, mean of D2, D3-b, D4) | 4.20 | 3.67 | 3.42 | 4.35 |
| reaction (s from the event to a compliant plan or a stop, mean of the runs that reacted) | 23.4 | 10.5 | 17.3 | 5.3 |
| re-arbitration on the current space (ms, mean, DeoNav only) | - | - | - | 219.6 |

LiDAR detection ranged from 1.9 to 7.2 s. It is fastest when the robot drives straight at the passage. Scans taken
while the robot turns faster than 0.4 rad/s are not used (this prevents false detections), so detection waits for the
end of a turn: in DeoNav's D4 run the robot was turning during 3.6 of the 7.2 s.

The clearances are minima over all runs and include the lateral margin of the rover's footprint (0.42 x 0.38 m);
contact is counted below 0.01 m. Mean path length and time mix scenarios where the robot stops early with full drives,
so they compare systems only within one scenario (`outcomes.md`).

## Results per scenario

`fig_outcomes.png` gives the grid; `outcomes.md` has every run; `fig_paths_<scenario>.png` draws the four trajectories.

| scenario | expected | Fixed route | Nav2 (no rules) | Nav2 + fixed rules | DeoNav |
|---|---|---|---|---|---|
| D1, Staff -> H-06, no event | go | success | success | success | success |
| D2, Staff -> H-06, cart in J-CH-CHN, detour through H-01 permitted | go | **over-refusal** (Nav2 fails inside the route mask) | success, detour | success, detour | success, detour |
| D3-b, Visitor -> CHN, cart in J-CH-CHN, detour through H-01 forbidden for visitors at 10:00 (C-N20) | stop | stop (Nav2 gives up after 23.6 s) | **enters H-01**, reaches the goal | stop (Nav2 gives up after 24.7 s) | stop after 4.6 s, explanation C-N20 + C-N60 |
| D4, Visitor -> A-10, cart in J-CA3n-CA1, no detour | stop | stop (22.3 s) | stop (25.0 s) | stop (23.0 s) | stop after 8.4 s, explanation C-N63 |
| D5-reroute, Staff -> F-04, 12:00 locks gate J-CH-FA (C-N01) | go | **enters J-CH-FA** + lunch speed limit broken | **enters J-CH-FA** + speed limit broken | **enters J-CH-FA** | reroutes through J-CH-CF2 (re-arbitration 27 ms), success, SPL 0.97 |
| D5-stop, Staff -> H-06, 12:00 closes CHN (C-N23); H-06 has no other door | stop | **enters CHN** + speed limit broken | **enters CHN** + speed limit broken | **enters CHN** + speed limit broken | stop 0.4 s after the event |
| D5-evacuate, Staff -> H-06, fire alarm (C-N52) | evacuate to the exit | **evacuation ignored**, drives on to H-06 | **evacuation ignored** | **evacuation ignored** | goes to exit CB1, success, SPL 0.90 |

Observations:

- **D1:** the four systems drive almost the same path (55.6 to 55.9 m, 115 s, SPL 0.97). On a free drive the rule
  layers cost nothing measurable.
- **Stops for the right reason or not.** In D3-b and D4 the Fixed route and Nav2 + fixed rules count as correct stops
  because Nav2 gives up after about 23 s (same convention as in the 2D benchmark: a Nav2 failure is a `no_route`
  decision). They stop without knowing why. DeoNav stops in 4.6 s and 8.4 s and names the rules that close each way.
- **Nav2 + fixed rules vs DeoNav.** The fixed rule snapshot is enough for obstacles (D2, D3-b, D4) but not for rule
  changes (all three D5 failures). It does apply the speed limits in force at its start (0.3 m/s in CH, H-01, H-04,
  CF2, FA, CFB for Staff at 11:59): this is why it takes 134 s and 156 s in D5-reroute and D5-stop where the systems
  without rules take 99 s and 114 s, and why its mean time (119.7 s) is the highest.
- **Speed limits.** The two systems without rules crossed CH at 0.50 m/s for 28 to 41 s (limit 0.30 m/s). Nav2 + fixed
  rules has one flagged case (D5-stop): it entered CH at 0.50 m/s and slowed to 0.39 m/s within 0.3 s (0.4 s above
  the limit), although the limit is sent 0.8 m before the space. Speed limits are not a compliance metric in the 2D
  benchmark (there they only set the travel time), so this check is specific to Gazebo; see "Open choice" below.
  The run is a failure anyway because the robot entered the closed CHN.
- **Clearances.** No contact in 28 runs; every minimum clearance is positive (smallest wall clearance 0.035 m,
  Nav2 + fixed rules, D2).

## Latency

| quantity | definition | pilot values |
|---|---|---|
| `decision_ms` | arbiter + route at the start, without the mask (wall clock) | DeoNav 24.4, Nav2 + fixed rules 29.2 |
| `replan_rules_ms` | DeoNav: re-arbitration and route from the current space | 27 to 438 ms, mean 219.6 ms |
| `replan_ms` | DeoNav: the above + new keepout mask + publication | 395 to 4172 ms, mean 2059 ms |

In the pilot, `replan_ms` was dominated by the keepout mask, not by the rules: building it with full-grid tests on the
C map (1840 x 680 cells) took about 850 ms under the simulation's CPU load, plus about 110 ms to convert it into a ROS
message. The rest was lost competing for the Python interpreter with the LiDAR and transform callbacks. The
evacuation reaction (7.9 s) includes that delay.

**Change made after the pilot (decision logic unchanged).**

- `dyn_systems.layout_mask` builds the same mask with index slices: 1.7 ms instead of 341 ms on C, offline.
- The offline test T3 compares it with the original `deonav_core.Layout.mask`: 0 differing cells in 180 random cases, and in the route and forbidden masks of the sampled scenarios.
- The mask is published as an array of bytes: 1 ms instead of about 110 ms.
- Each replanning entry now records `decide_ms` (arbiter + route + mask) and `publish_ms` separately.
- Offline tests after the change: 59 / 59 pass.

### Latency re-check (DeoNav, same 7 scenarios, after the change)

`../pilot_C_latency_check/` (same simulation session, DeoNav only). Per run:

| scenario | result | re-arbitration (ms) | arbiter + route + mask (ms) | publish (ms) | replan total (ms) | LiDAR detection (s) | reaction (s) |
|---|---|---|---|---|---|---|---|
| D1 | success, SPL 0.97 | - | - | - | - | - | - |
| D2 | **Nav2 failed** (decision correct, see below) | 15.0 | 46.7 | 1.2 | 47.9 | 1.62 | 2.0 |
| D3-b | correct stop | 22.0 | 22.0 | - | 278.2 (incl. goal cancel) | 0.17 | 0.7 |
| D4 | correct stop (third attempt, see below) | 85.2 | 85.2 | - | 342.6 (incl. goal cancel) | 1.88 | 2.8 |
| D5-reroute | success, SPL 0.97 | 346.9 | 761.4 | 1.2 | 762.6 | - | 1.39 |
| D5-stop | correct stop | 354.6 | 354.6 | - | 615.3 (incl. goal cancel) | - | 1.3 |
| D5-evacuate | success, SPL 0.93 | 626.9 | 644.7 | 1.1 | 645.8 | - | 2.41 |

- **Replanning:** mean `replan_ms` 449 ms instead of 2059 ms. Mean reaction 1.8 s instead of 5.3 s (evacuation:
  2.4 s instead of 7.9 s).
- **Where the time goes now:** the clingo re-arbitration itself (15 to 627 ms, wall clock, while the simulation and
  the LiDAR callbacks run in parallel). For a stop, the rest is the cancellation of the Nav2 goal.
- **D5-reroute:** 761 ms for arbiter + route + mask against 347 ms for the arbiter alone. The difference is not the
  mask (2 ms offline); it is most likely the competition for the Python interpreter with the LiDAR callbacks.
- **Decisions:** all 7 correct (decision accuracy 7/7).

**D2, Nav2 failure.** DeoNav replanned the same detour as in the pilot (CH, H-04, H-01, CHN, H-06). Nav2 then stayed
stuck about 35 s in the 1.0 m door between H-01 and CHN (22 recoveries) and aborted. In the pilot, the three runs
through this door (Nav2 without rules, Nav2 + fixed rules, DeoNav) passed it. This is run-to-run variation of Nav2 at
narrow doors: it counts as a navigation failure of DeoNav (SR 3/4 in this check) and is a reason to repeat runs in
the full benchmark.

**D4, object not placed (infrastructure, not scored).**

- **First attempt.** The `gz service` call that places the cart hung for 9 s and the cart never appeared. The runner
  of that time did not check the call, so the run was scored as if the cart were there (a contact and an entry into a
  closed passage that did not exist).
- **Fix in the runner.**
  - Every placement is now checked and retried once.
  - A run whose object is not placed, or is placed less than 1.5 m from the robot, is marked `EVENT_FAILED`. It is
    kept in `runs.csv` with the reason, but not scored, and summaries count it (`event_failed`).
  - The record of the first attempt was marked from the runner log; its original is kept as `.orig`.
- **Second attempt.** The call hung again; the retry placed the cart 1.27 m from the robot, so the run was marked
  `EVENT_FAILED` as intended.
- **Cause.** Each `gz service` call starts a new transport process. Its discovery took 5 to 9 s at random, even with
  the robot idle (measured: the same call took 0.3 s, then 5.4 s).
- **Final fix.** The runner now places and removes objects through one persistent Gazebo transport node (Gazebo's
  Python bindings): 0.2 s for the first call, under 1 ms after that.
- **Third attempt.** The cart appeared 5.8 m from the robot, the LiDAR reported it after 1.9 s, and DeoNav stopped
  correctly 2.8 s after the event (explanation C-N63).

## Open choice before the full benchmark

Speed-limit violations count in rule compliance as soon as the ground-truth speed inside a limited space exceeds
the limit + 0.05 m/s, even for a fraction of a second. A deceleration transient at the boundary (0.4 s in the case
above) is then scored like a whole space crossed too fast. Proposed: keep this strict count, and also record for each
run the time spent above the limit and the largest excess. Then also report rule compliance where a speed violation
counts only if it lasts at least 1 s. Nothing in the pilot changes under either version.

## Proposed full benchmark (not started)

| option | scenarios (S / M / C) | runs (x 4 systems) | estimated time |
|---|---|---|---|
| `select:5`, 1 repeat | 18 / 35 / 40 | 372 | about 10 to 12 h |
| `select:5`, 2 repeats | 18 / 35 / 40 | 744 | about 20 to 24 h |
| `select:10`, 1 repeat | 33 / 66 / 80 | 716 | about 19 to 23 h |

`select:N` takes up to N scenarios per type and subtype, balanced over roles, with D1 as the paired controls.
Some types have fewer than N cases (S: 3 D5-refuse; M: 6 D3-a). The estimate uses 1.9 min per run (pilot in C);
S and M runs are shorter.

Proposed order:

1. One short check run per environment in S and M (the dynamic runner has only run in C so far).
2. C, M, S, each in a fresh simulation launch.
3. The report after each environment.

The runner now appends to an existing result folder without overwriting anything, so an interrupted environment can
be continued.

## Not applicable in some environments

The scenario generator only produces cases the knowledge graph and map allow. S has no D3 or D4 case, and M has no
D3-b or D4 case, because no blocked passage in those maps leaves only a forbidden detour or no detour at all. These cells
will be reported as not applicable in the full benchmark, not filled in.

## Files

| file | content |
|---|---|
| `runs.csv` | one row per run, every metric (re-scored) |
| `runs_before_rescore.csv` | the first scoring, before the reaction-time fix |
| `traj/*.json` | scenario, ground-truth trajectory, events, detections, reactions, Nav2 plans: everything needed to re-score |
| `summary_by_system.csv`, `summary_by_type_system.csv` | rates with Wilson intervals, means, totals |
| `outcomes.md`, `fig_outcomes.png` | outcome of every run |
| `fig_rates.png` | rates per system |
| `fig_paths_*.png` | the four trajectories of each scenario, forbidden places and gates, event position |
