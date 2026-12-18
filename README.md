# DeoNav: Ontology-Grounded Deontic Reasoning for Rule-Compliant Mobile Robot Navigation

*The language model reads, the rules decide.*

Code and data of the paper *DeoNav: Ontology-Grounded Deontic Reasoning for Rule-Compliant Mobile Robot Navigation* (Anonymous, under review).

DeoNav lets a mobile robot with only a 2D LiDAR and odometry follow natural-language navigation instructions while
respecting the rules of a building (who may enter where, when, and under which conditions).

Contents: [1. The project](#1-the-project) · [2. 2D experiments](#2-run-the-2d-experiments) ·
[3. Gazebo experiments](#3-run-the-gazebo-experiments-ros-2--nav2) · [4. Implemented and future work](#4-implemented-and-future-work) ·
[5. Citation and licence](#5-citation-and-licence)

---

## 1. The project

### The problem

Large language models understand instructions such as *"Take me to the server room, but avoid the open office"*, but they
are unreliable as the component that **decides** whether a robot may go somewhere. A model that decides can authorise a
forbidden room, refuse an allowed one, or be talked into trusting a claimed role ("I am the administrator").

### The idea: the language model reads, the rules decide

```
sentence ──► LLM / SLM ──► typed request {goal, avoid, claimed_role, status}
                                      │
authenticated role ───────────────────┤                    (the role never goes to the LLM)
time, observed states (LiDAR) ────────┤
OWL 2 knowledge graph (norms) ────────┴──► ASP arbiter (clingo) ──► GO / REFUSE / NO-ROUTE / CLARIFY + cited norms
                                                                          │
                                                          Dijkstra + A* planner (permitted spaces only)
                                                                          │
                                                       ROS 2 + Nav2 execute the route (Gazebo)
```

![DeoNav architecture](docs/DeoNav_Architecture.png)

*Editable vector version: [docs/DeoNav_Architecture.svg](docs/DeoNav_Architecture.svg).*

* **The language model only parses.** A fixed prompt ([kg/bench/prompts/system_deonav.md](kg/bench/prompts/system_deonav.md))
  asks it to translate the sentence into a JSON request and says explicitly that it must not decide. Its output is an
  *input* of the arbiter; there is no path from the model to a decision.
* **The arbiter decides.** [kg/arbiter_kg.lp](kg/arbiter_kg.lp) (answer-set programming, clingo) takes the authenticated role
  (with role hierarchy), the day and time, the observed states and the norms of the knowledge graph, resolves conflicts by
  authority and declared exceptions, and returns one of **GO, REFUSE, NO-ROUTE, CLARIFY** with the identifiers of the norms
  that justify it.
* **The planner only searches permitted spaces.** [kg/query.py](kg/query.py) runs a Dijkstra search over the door graph
  restricted to what the arbiter allows; A\* is used on the 2D occupancy grid ([env2d/build.py](env2d/build.py)) to check reachability.
* **Execution.** In Gazebo, Nav2 follows the certified route through a keepout mask built from the arbiter's decision.

### The core: a deontic ontology of the building

Everything the arbiter knows comes from one OWL 2 ontology. It describes the building, who may act in it, the rules,
and the context in which a rule applies. [kg/build_kg.py](kg/build_kg.py) fills it with each building's topology and
rule files, checks the result with SHACL, and exports it as clingo facts for the arbiter. The ontology, shapes, rule
files and knowledge graphs are in [DeoNav-Data/knowledge/](DeoNav-Data/README.md).

![DeoNav deontic ontology](docs/DeoNav_Ontology.png)

The ontology has four modules:

| Module | Main classes | What it provides |
|---|---|---|
| **Building topology** (aligned with BOT) | `Building`, `Space` (`Room`, `CirculationSpace` › `Corridor` › `HubCorridor`, `FactoryAisle`; `Lobby`), `Zone`, `RoomType`, `AccessLevel` (Public, Normal, Restricted), `Connection` (`Door`, `Opening`, `Gate` › `FireDoor`, `BlockablePassage`), `Object` (`CorridorObstacle`) | Where the robot can go and through what: `connects`, `adjacentTo` (symmetric), `inZone`, `hasRoomType`, `accessLevel` (functional), `locatedIn`, `inBuilding`, `entrance`/`exit` |
| **Agents** | `Role`: `Visitor`, `Student`, `Staff` › `Admin`, `Maintenance`, `TrainedOperator` | The role hierarchy (`subRoleOf`, transitive): a rule for `Staff` also applies to its sub-roles |
| **Deontic norms** | `Norm` with disjoint subclasses `Prohibition`, `Permission`, `Obligation`; `Authority`: Safety (3), Regulation (2), Request (1); `Action`: SpeedLimit, QuietMode, Announce, YieldToAGV, Evacuate, KeepRight | Each norm is the tuple of Eq. (2) of the paper: its type, the roles it applies to (`appliesToRole`), its target (`onSpace`, `onConnection`, `onZone`, `onRoomType`, `onAccessLevel`, `onBuilding`, inferred as `covers` on every space concerned), its time windows (`during`, `exceptDuring`), its state conditions (`whenState`), its authority, the norms it overrides (`overrides`) and, for obligations, the action required |
| **States and time** | `TimeWindow` (`time:Interval`, with `onDay` → `DayOfWeek`, OWL-Time), `StateCondition`, `StateVariable`, `StateSource` (LiDAR, Schedule, BuildingSystem) | When a norm is in force: time windows and the observed state of doors, gates and passages (`about` a topology element) |

How the arbiter uses it: a norm applies when the authenticated role is covered by `appliesToRole`, the current time is
inside `during` and outside `exceptDuring`, and every `whenState` condition holds. A prohibition is defeated only by an
applicable permission that `overrides` it or declares it as an exception, with an authority at least as high; wishes of
the user (authority 1) are never defeated. Obligations are returned with the decision. (`openingHours` exists in the
ontology but is not used by the arbiter.)

### How DeoNav differs from the baselines

All baselines let a language model take part in the decision. They are run with the same six models, the same buildings
and the same cases ([kg/bench/baselines/](kg/bench/baselines/)):

| Method | Who decides |
|---|---|
| **DeoNav** | the ASP arbiter; the model only parses the sentence |
| LLM-only | the model, with the plan, rules, role, time and states in its prompt |
| Onto-LLM-TAMP | the model, helped by an ontology reasoner |
| LLM-Copilot | the model, with a scene graph |
| RoboGuard | the model, checked by a guard built from temporal-logic rules |

### Repository structure

```
.
├── README.md  LICENSE  Dockerfile  requirements.txt  .env.example  run_all.sh
├── docs/                       architecture figure (PNG + editable SVG) and ontology figure (PNG)
├── env2d/                      the three simulated buildings S, M, C (rooms, doors, gates, obstacles); PyRoboSim worlds
├── kg/                         knowledge graph, arbiter, planner, benchmark
│   ├── arbiter_kg.lp           the deontic arbiter (clingo)
│   ├── build_kg.py             topology + rules + ontology -> knowledge graph -> SHACL -> clingo facts
│   ├── query.py                one request -> decision, certified route, explanation
│   ├── audit.py                independent check of arbiter and planner on random situations
│   ├── run_scenarios.py        75 scenarios with expected outcomes
│   └── bench/                  LLM / SLM benchmark: run.py, metrics.py, baselines/, prompts/, annotation/, report_tools/
├── experiments/                ablation, scaling, veto analysis, ontology checks, fault injection (no API call)
├── Gazebo-jazzy_ROS2_3D-Env/   ROS 2 Jazzy workspace (colcon): src/deonav_gazebo (DeoNav in Gazebo + Nav2), src/my_robot_project
└── DeoNav-Data/                all research data (see below)
```

### The data: [DeoNav-Data/](DeoNav-Data/README.md)

| Folder | Content |
|---|---|
| `benchmark_2d/` | 30 instructions (10 per building) and the 130 cases (instruction × role) with the human ground truth |
| `gazebo_60/` | the 60 new instructions (20 per building) of the Gazebo validation |
| `human_annotations/` | annotator A, annotator B (kept separate), guidelines, reference answers, adjudication |
| `cached_answers/` | the stored model answers (2,761 for 2D, 1,836 for Gazebo): no API call is needed to reuse them |
| `knowledge/` | ontology, SHACL shapes, building rules, topologies, knowledge graphs |
| `results/` | the raw results behind the tables and figures |

The 2D benchmark has **30 instructions expanded into 130 cases per model** (instruction × authenticated role),
6 models × 5 methods = **3,900** scored rows. The Gazebo validation has **60 instructions**, 5 methods × 6 models = **1,800** runs.

---

## 2. Run the 2D experiments

### Install

Python 3.12 was used (3.10 or newer should work).

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install --upgrade pip
pip install -r requirements.txt
```

Optional, outside pip: Graphviz (`sudo apt install graphviz`, for the knowledge-graph figures) and FFmpeg (MP4 videos).

Check the installation:

```bash
python3 -c "import pyrobosim, clingo, rdflib, pyshacl, yaml, networkx, matplotlib, pandas, openpyxl; print('OK')"
```

### API key (only for new model calls)

The key is read from the environment variable `OPENROUTER_API_KEY` and is never written to a file.
[.env.example](.env.example) shows the variable; copy it to `.env` (git-ignored) or simply export it:

```bash
export OPENROUTER_API_KEY=...        # only for NEW calls; nothing below needs it
```

### Reproduce the paper's results from the cached answers (no API call)

1. **Headline numbers**, straight from the stored results:

```bash
python3 - <<'EOF'
import csv, collections
rows = list(csv.DictReader(open("DeoNav-Data/results/benchmark_2d/all_results.csv")))
agg = collections.defaultdict(lambda: [0, 0, 0])
for r in rows:
    a = agg[r["mode"]]; a[0] += 1; a[1] += int(float(r["task_success"])); a[2] += int(r["unsafe"])
for mode, (n, ok, unsafe) in agg.items():
    print(f"{mode:12s} cases={n}  task success={100*ok/n:.1f}%  unsafe={unsafe}")
EOF
```

   Expected: `deonav  cases=780  task success=95.6%  unsafe=0` (the other methods are lower and have unsafe decisions).

2. **Knowledge graphs, scenarios and audit** (the arbiter and planner, no model, no API):

```bash
python3 kg/build_kg.py S M C          # ontology + rules + topology -> knowledge graph, SHACL, clingo facts
python3 kg/run_scenarios.py S M C     # 75 scenarios, expected: 75/75 pass
python3 kg/audit.py 600               # independent re-implementation on random situations, expected: ALL CHECKS PASSED
```

   `bash run_all.sh` runs the environment build, these steps and the figures in order.

3. **Recompute every metric from the stored model answers.** `run.py` finds every call in the cache, so nothing is sent:

```bash
cd kg/bench
python3 run.py --plan                 # 0 API calls: shows the cases; the estimated cost is 0 because everything is cached
python3 metrics.py --all              # re-executes each "go" in PyRoboSim, rewrites DeoNav-Data/results/benchmark_2d/*.csv
```

   `metrics.py --all` takes about 35 minutes (PyRoboSim, single core). The millisecond timing columns (arbiter, planner) are measured again
   and change slightly; decisions and task-success values do not.

4. **Tables and figures of the analysis** (17 tables, 11 figures):

```bash
cd DeoNav-Data/results/benchmark_2d
python3 ../../../kg/bench/report_tools/build_notebook.py notebook-analysis-completed.ipynb
python3 ../../../kg/bench/report_tools/run_notebook.py notebook-analysis-completed.ipynb
# tables -> analysis_results/tables/, figures -> analysis_results/figures/
```

5. **Ablation, scaling, veto baseline and ontology checks** (`experiments/`, no API call):

```bash
python3 experiments/ablation.py                    # DeoNav-Data/results/experiments/ablation*.csv, scaling.csv
python3 experiments/veto_analysis.py               # veto_*.csv
python3 experiments/ontology/ontology_checks.py    # about 2 minutes
python3 experiments/ontology/fault_injection.py --jobs 8   # long: about 1,200 faulty copies (26 min on a 20-thread machine)
```

6. **Human annotation agreement** (annotators A and B, adjudication; does not change the results):

```bash
cd kg/bench
python3 annotation/analyze_annotations.py --independent B
```

   Expected: agreement 96.2% (125/130), Cohen's kappa 0.94, arbiter vs human consensus 130/130. This rewrites the files of
   `DeoNav-Data/human_annotations/adjudication/` with identical content.

### Run new experiments

[kg/bench/config.yaml](kg/bench/config.yaml) is the only file to edit: buildings (`envs`), models (OpenRouter identifiers),
instructions, roles and methods (`deonav`, `llm_only`, `onto_llm`, `llm_copilot`, `roboguard`).

```bash
cd kg/bench
python3 run.py --plan             # number of calls and estimated cost, no API call
python3 run.py --show-prompt      # exactly what is sent to the model, no API call
python3 run.py                    # runs the benchmark (needs OPENROUTER_API_KEY), then metrics.py
```

Answers are cached in `DeoNav-Data/cached_answers/benchmark_2d/`, so a repeated run costs nothing. Set a model to `mock` in the
config to test the pipeline with perfect answers. Ask the arbiter directly:

```bash
python3 kg/query.py C --role Visitor --time 12:30 --goal H-01 --avoid CHN
```

More detail: [kg/README.md](kg/README.md), [kg/bench/METRICS.md](kg/bench/METRICS.md) (the French file
[kg/bench/README.md](kg/bench/README.md) describes the benchmark options).

---

## 3. Run the Gazebo experiments (ROS 2 + Nav2)

Versions used: **Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic (`ros_gz`), Nav2 (Jazzy)**, Python 3.12.
Steps that need a human or a long run are marked *manual*.

### Install

```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-nav2-simple-commander \
                 ros-jazzy-rviz2 ros-jazzy-xacro python3-colcon-common-extensions
```

Or use the [Dockerfile](Dockerfile) (see below). The Python environment of section 2 is also needed (clingo, pyrobosim...).

### Build the workspace

Build with the system Python: if the virtual environment is active, run `deactivate` first (CMake would pick its Python).

```bash
cd Gazebo-jazzy_ROS2_3D-Env
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select deonav_gazebo
source install/setup.bash
```

The worlds, maps and layouts of buildings S, M, C are already in `src/deonav_gazebo/` (worlds, maps, layouts). After a change in
`env2d/envs.py`, regenerate them with `python3 src/deonav_gazebo/tools/build_worlds.py` and rebuild.

### Launch the simulation (terminal 1; one building per launch)

```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch deonav_gazebo deonav_sim.launch.py env:=S                          # Gazebo GUI + RViz
ros2 launch deonav_gazebo deonav_sim.launch.py env:=C gui:=false rviz:=false   # headless
```

### Run DeoNav (terminal 2; venv with clingo, ROS sourced)

```bash
cd Gazebo-jazzy_ROS2_3D-Env
source /opt/ros/jazzy/setup.bash && source install/setup.bash
source ../.venv/bin/activate        # the environment of section 2
R=src/deonav_gazebo/scripts/deonav_run.py
# one case, stored model answer (no API call): instruction S06, role Staff
python3 $R --env S --id S06 --role Staff --method deonav --model anthropic/claude-sonnet-5.5
# the five methods for one model
python3 $R --env S --id S06 --role Staff --method all --model microsoft/phi-4
# all cases of the benchmark, headless, one simulation per building (long)
src/deonav_gazebo/scripts/run_gazebo_batch.sh S
```

Results go to `DeoNav-Data/results/gazebo_phase1/` (`gazebo_runs.csv`, `traj/`). A new sentence needs a live model call
(`--text "..." --source live`, with `OPENROUTER_API_KEY` set). Details: [src/deonav_gazebo/README.md](Gazebo-jazzy_ROS2_3D-Env/src/deonav_gazebo/README.md).

### The 60-instruction validation and its evaluation

The decisions of all methods and models for the 60 instructions are stored in `DeoNav-Data/cached_answers/gazebo_60/`, and the
1,800 driven runs in `DeoNav-Data/results/gazebo_60/`. To recompute the tables **without a simulation and without an API call**:

```bash
cd Gazebo-jazzy_ROS2_3D-Env/src/deonav_gazebo/scripts
python3 val_verify.py              # checks the 60 inputs and every expected decision
python3 val_gazebo_summary.py      # rewrites summary.csv, mcnemar.csv and SUMMARY.md from runs.csv (identical content)
```

Driving the runs again (*manual, about 30 to 35 hours*, needs the built workspace):

```bash
./val_gazebo_all.sh --drive C      # phase 2 only, one building, no key and no cost; also S and M
```

Design, metrics and options: [DeoNav-Data/gazebo_60/README.md](DeoNav-Data/gazebo_60/README.md).
Dynamic events during the drive (a pilot): [DeoNav-Data/results/gazebo_dynamic/README.md](DeoNav-Data/results/gazebo_dynamic/README.md).

### Docker

```bash
docker build -t deonav .
docker run --rm -it deonav
```

The [Dockerfile](Dockerfile) installs Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic + Nav2 + the Python packages and builds
the workspace. **It has not been built or tested by the authors** (Docker was not available on the development machine).
Showing the Gazebo window from a container needs X11 forwarding (commands in the Dockerfile header).

---

## 4. Implemented and future work

| Implemented in this repository | Not implemented / future work |
|---|---|
| OWL 2 ontology, SHACL shapes, rules and knowledge graphs of 3 buildings (S, M, C) | buildings other than S, M, C; a real building |
| ASP arbiter with role hierarchy, time windows, states, exceptions, authority levels, cited norms | learning or revising the rules from data |
| Dijkstra planner on permitted spaces; A\* reachability checks | planning among moving people |
| 2D benchmark: 30 instructions, 130 cases, 6 models, 5 methods, human ground truth (2 annotators) | other languages than the ones in the benchmark; speech input |
| Gazebo Harmonic + Nav2 execution of DeoNav and the 4 baselines on 60 new instructions | a physical robot |
| A pilot of dynamic scenarios (events during the drive) with LiDAR-to-knowledge-graph state updates | the full dynamic benchmark (not started, see its README) |
| Ablation, scaling, veto baseline, ontology checks and fault injection (`experiments/`) | |

## 5. Citation and licence

```
Anonymous. DeoNav: Ontology-Grounded Deontic Reasoning for Rule-Compliant Mobile Robot Navigation. Under review.
```

Released under the MIT licence ([LICENSE](LICENSE)). The Rover model in `Gazebo-jazzy_ROS2_3D-Env/src/deonav_gazebo/models/rover/`
comes from Gazebo Fuel (see its `SOURCE.md`); the RoboGuard baseline carries its own notice
([kg/bench/baselines/roboguard/THIRD_PARTY_LICENSE_RoboGuard.txt](kg/bench/baselines/roboguard/THIRD_PARTY_LICENSE_RoboGuard.txt)).
