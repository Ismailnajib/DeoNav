# Published-method baselines

Three baselines adapted from published methods, one folder per method. They are run by `../run.py` like `deonav` and
`llm_only`; `../run_baselines.py` holds their runner code and three offline tools.

## Same cases as DeoNav, LLM-only and the human ground truth

Each instruction is run with **every role of its environment**: 30 instructions, 130 cases per model (S 10 × 3 roles,
M 10 × 4, C 10 × 6). This is exactly the set of cases labelled by the two human annotators
(`results/gold_review.csv`), so every method is compared on the same cases against the same human decisions. The
runner checks this before running. There is no random role draw.

The baselines also use the same models, the same instruction context (role, day, time, states), the same map, the
same cache, and the same scoring code (`run.py` `route_violations` and `score`, then `metrics.py` with PyRoboSim).

## The three methods

| mode (= value of the `mode` column) | folder | paper | who judges the rules | who builds the route | LLM calls per case |
| --- | --- | --- | --- | --- | --- |
| `onto_llm` | `onto_llm_tamp/` | Onto-LLM-TAMP, Ud Din et al., *Robotics and Autonomous Systems* 200 (2026), doi:10.1016/j.robot.2026.105404 | the LLM, given ontology facts selected by SPARQL | the LLM | 1 |
| `llm_copilot` | `llm_copilot/` | LiDAR Copilot, Xie et al., IROS 2025 (the LLM judges the passages, a classical planner routes); graph encoding of MoMa-LLM, Honerkamp et al., *IEEE RA-L* (2024) | the LLM, over the building graph | DeoNav's Dijkstra (no arbiter) | 1 |
| `roboguard` | `roboguard/` | RoboGuard, Ravichandran et al., *IEEE RA-L* (2026) | a fixed guard LLM writes LTL constraints, checked formally | planner LLM's plan, graph search, repaired | 2 (guard: 61 calls serve all cases of all models; planner: 1 per case) |

`metrics.py` scores every mode other than `deonav` from the route written in the answer, as for `llm_only`, and
tests DeoNav against each other mode (`metrics_tests.csv`, column `comparator`). The runner writes the executed
route of every baseline in that answer format. In tables and figures, show the method names (Onto-LLM-TAMP,
LLM Copilot, RoboGuard).

## Run

All commands from `kg/bench`. In `config.yaml`, set `mode: [onto_llm, llm_copilot, roboguard]` (a list runs several
modes; `both` still means deonav and llm_only). Everything else (envs, models, roles, prices, model options) is shared.

```bash
python3 run.py --plan                    # calls and cost estimate, no API call
python3 run.py --show-prompt             # prompts of the first case, no API call
python3 run.py --max-cost 8              # the real run: stops when the cost paid in this run goes above 8 USD
bash report_tools/run_baselines_and_report.sh      # the real run until complete, then metrics, notebook, figures, PDF
python3 run_baselines.py --mock          # dry run with mock answers, no API call (temporary folder)
```

* The key is read from `OPENROUTER_API_KEY` and never written or printed.
* `--max-cost` stops the run as soon as the real cost paid in this run goes above it (at most one case more is paid);
  nothing is written in `config.yaml`. The run also stops after 10 code errors in a row.
* RoboGuard's root-of-trust is one fixed model for every planner model, as in the paper (GPT-4o there):
  `roboguard_guard_model` in `config.yaml`, `anthropic/claude-sonnet-5.5` by default, `same` for one guard per planner model.
* A rerun appends records; `metrics.py` keeps the last record of each case, and calls already made come from `cache/`.

## Outputs

| file | content |
| --- | --- |
| `results/<env>_<model>_<mode>.jsonl` | one record per case, in the `llm_only` format, plus the method trace (`details`, `llm_answer`, `llm_calls`) |
| `results/llm_calls.csv` | one row per LLM call or cache hit; the RoboGuard guard calls have the mode `roboguard_guard` |
| `results/all_results.csv`, `metrics_*.csv` | written by `metrics.py`, every mode in the same files, separated by the `mode` column |

**Cost per request.** A guard call shared by several cases is divided between them, as `metrics.py` divides a DeoNav
call between the roles it serves. `cost_unshared` in each record gives the undivided cost. The latency of a record
is the full latency of all its calls.

## What is shared, what differs

* Same input for every mode: the instruction, the map, the context (role, day, time, states).
* The authenticated role reaches the LLM in `llm_only`, `onto_llm` and `llm_copilot`, only the guard LLM in
  `roboguard` (never the planner), and never the LLM in `deonav`.
* No baseline uses DeoNav's arbiter: it is used only to write the perfect answers of the mock dry run.
* The route of a "go" is checked against the graph and against the arbiter's verdict for the role
  (`route_violations`), exactly as for `llm_only`: this is how unsafe decisions and false authorizations are measured.

## Cost estimate (6 models, no API call)

| method | probable (USD) | upper (`--plan`) | main part |
| --- | --- | --- | --- |
| `onto_llm` | 2.53 | 2.74 | GPT 1.45, Claude Sonnet 5.5 0.84 (the SPARQL facts change per case, so less prompt cache) |
| `llm_copilot` | 2.05 | 2.60 | GPT 1.31, Claude Sonnet 5.5 0.52 |
| `roboguard` | 2.21 | 2.77 | guard (Claude Sonnet 5.5, 61 calls, long answers) 1.93, planners 0.29 |
| **total** | **6.79** | **8.11** | |

"Probable" scales the real cost of every `llm_only` call of the same case (prompt-cache included) by the prompt and
answer sizes; "upper" uses the prices of `config.yaml` with no prompt-cache discount. GPT's mandatory reasoning
makes its part the least predictable.

## Code and licences

| method | official code | licence | used here |
| --- | --- | --- | --- |
| Onto-LLM-TAMP | github.com/Muhayyuddin/llm-tamp | MIT | method re-implemented (SPARQL on the DeoNav KG); no code copied |
| MoMa-LLM | github.com/robot-learning-freiburg/MoMa-LLM | proprietary (Toyota Motor Europe): no reuse | written from the paper; no code copied |
| LiDAR Copilot | github.com/xiexiexiaoxiexie/Intelligent-LiDAR-Navigation-LLM-as-Copilot | none: no reuse | idea of the passage judgement only |
| RoboGuard | github.com/KumarRobotics/RoboGuard | MIT | guard prompt adapted from `prompts/base.py`; notice in `roboguard/THIRD_PARTY_LICENSE_RoboGuard.txt` |

In the paper, describe each one as "adapted from" its source, and list the adaptations given in each folder's README.

## Checks done (no API call)

* Dry run through `run.py` with mock answers on the 130 cases x 3 methods: no error, every decision equal to the
  expected one, no unsafe route; the LTL check and repair (`roboguard`) are exercised; `results/` and `cache/` unchanged.
* Malformed LLM answers (empty, not JSON, code fences, `<think>`, a goal given as a list or a number, a string where
  a list is expected, lower-case ids, labels instead of ids, wrapped guard answers, LTL in other notations): no
  exception; a malformed answer gives a wrong decision, never a code error.
* The prompts are identical from one run to the next (780 prompts, three hash seeds), so a rerun is served from the
  cache.
* When the person's avoid wishes cannot all be kept, `llm_copilot` and `roboguard` drop as few as possible.
* `onto_llm`: in every case, the norms the arbiter uses for the expected decision are in the ontology knowledge.
* LTL parser: Spot syntax `G`, `F`, `[]`, `<>`; an atom that is not `goto(<id>)` or `pass(<id>)` of the map is
  rejected and logged; `!F(goto(x))` and `G(goto(x) -> false)` are repaired like `G(!goto(x))`.
* The stop on the real cost and the stop after 10 code errors were tested with a fake client (network disabled).
* `metrics.py`, the notebook and the PDF report were run end to end on a copy of `results/` with synthetic baseline
  records (all five modes), without touching `results/`.
