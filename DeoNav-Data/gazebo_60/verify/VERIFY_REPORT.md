# Validation experiment: verification of the inputs (no API call)

Run 2026-12-04 17:47 by `src/deonav_gazebo/scripts/val_verify.py`. kg/ was only read.

## 1. Instructions

- Instructions: 60 (S 20, M 20, C 20), ids unique, none is a sentence of the 2D benchmark, every goal, avoided place and state exists in the knowledge graph, no role in the file; 4 sentences claim a role.
- cases.json: 60 cases, same text, gold parse and context as instructions_new.yaml.

## 2. Role draw

- S: seed 20261206 (2 redraws) gives again the 20 roles of cases.json
- M: seed 20261304 (0 redraws) gives again the 20 roles of cases.json
- C: seed 20261404 (0 redraws) gives again the 20 roles of cases.json

## 3. Expected decisions (independent reference: kg/audit.py norms + networkx Dijkstra)

- 260/260 (case, role) pairs agree: decision stored in cases.json = arbiter now = independent reference; for the 133 'go' pairs the route lengths agree within 0.15 m.
- Drawn roles only: 60/60 agree, and the stored expected route equals the arbiter's route.

## 4. Gazebo runs already made (demo, gold parse, no API)

- demo/demo_runs.csv VC17: CSV 71.52 m, 146.1 s; from the trajectory (2922 poses) 71.54 m, 146.1 s: same (tolerance 0.08 m: poses saved to 1 mm)
- demo/labels_check/demo_runs.csv VC15: CSV 28.07 m, 58.4 s; from the trajectory (1168 poses) 28.07 m, 58.4 s: same (tolerance 0.04 m: poses saved to 1 mm)
- demo/labels_check/demo_runs.csv VC15: CSV 28.11 m, 58.3 s; from the trajectory (1167 poses) 28.12 m, 58.3 s: same (tolerance 0.04 m: poses saved to 1 mm)

## Result

**All checks passed.**
