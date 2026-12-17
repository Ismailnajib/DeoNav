# DeoNav latency re-check (C, 3 December 2026)

DeoNav only, the 7 pilot scenarios, after two changes:

- the faster keepout-mask construction, identical cells (offline test T3);
- publishing the mask as bytes.

The results and their discussion are in `../pilot_C/PILOT_REPORT.md` ("Latency re-check").

`runs.csv` has 9 rows: the 7 scenarios plus two re-runs of D4.

| D4 run | outcome | `traj/` record |
|---|---|---|
| first attempt | the object could not be placed (gz service call hung for 9 s). Marked `EVENT_FAILED` from the runner log; the original record is `traj/...__r1.json.orig` | `...__r1.json` |
| second attempt | object placed 1.27 m from the robot (too late), `EVENT_FAILED` | `...__r1__2.json` |
| third attempt | persistent Gazebo transport node; valid run | `...__r1__3.json` |

Runs marked `EVENT_FAILED` are kept, but not scored: the summaries count them (`event_failed`) and compute every rate
over the 7 valid runs.
