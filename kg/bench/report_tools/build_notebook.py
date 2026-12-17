"""Builds DeoNav-Data/results/benchmark_2d/notebook-analysis-completed.ipynb (cells only; execution is done by run_notebook.py)."""
import sys
from pathlib import Path

import nbformat as nbf

OUT = Path(sys.argv[1]) if len(sys.argv) > 1 else Path("notebook-analysis-completed.ipynb")
INTERP = Path(__file__).with_name("interpretation_cells.py")

cells = []


def md(s):
    cells.append(nbf.v4.new_markdown_cell(s.strip("\n")))


def code(s):
    cells.append(nbf.v4.new_code_cell(s.strip("\n")))


# =====================================================================================================
md(r"""
# DeoNav vs LLM-only and published-method baselines: statistical analysis and publication figures

**Input:** `all_results.csv` (one row per environment × model × mode × instruction × role), the data source of every
analysis. Two more files are read once, in Section 1, to document the ground truth: `gold_review.csv` (the human ground
truth used by `metrics.py`, column `human_decision`) and `../annotation/consensus.csv` (the labels of each annotator).
**Outputs:** `analysis_results/figures/` (PNG 300 dpi + PDF), `analysis_results/tables/` (CSV), `analysis_results/report/` (Markdown).

**Compared methods** (each one is analysed when its rows are present in `all_results.csv`)
- **DeoNav**: the LLM only parses the instruction (goal, avoid-list, claimed role); a formal deontic arbiter and a rule-aware planner decide and plan.
- **LLM-only**: the LLM receives the map, the rules, the authenticated role and the context, and decides and plans alone.
- Published-method baselines, re-implemented on the same cases (code in `kg/bench/baselines/`):
  - **Onto-LLM-TAMP** (Robotics and Autonomous Systems, 2026): ontology facts retrieved by SPARQL are given to the LLM, which decides and writes the route.
  - **LLM Copilot** (LiDAR Copilot, IROS 2025, with the scene-graph encoding of MoMa-LLM): the LLM returns the places that are blocked or to avoid; a graph planner builds the route.
  - **RoboGuard** (IEEE RA-L, 2026): a fixed guard LLM turns the rules and the context into temporal-logic constraints; a planner LLM without the rules proposes a plan, which is checked and, if needed, repaired.

DeoNav is compared with **each** other method on the same cases (paired design); every comparison has its own Holm families.

**Statistical approach (summary)**
- Every case is observed under every method → **paired design** (pairs = environment × model × instruction × role).
- Cases are **not independent**: all roles of one instruction share the same sentence, and in DeoNav they also share one LLM call.
  The independent unit is therefore the **instruction** (30 clusters). All confidence intervals are **cluster bootstrap** intervals
  (instructions resampled), and the primary paired tests are **cluster-level**: clustered McNemar test (Durkalski et al., 2003)
  for binary outcomes and Wilcoxon signed-rank on cluster-level paired differences for numerical outcomes.
- API latency, tokens and cost are analysed **per API call** (a DeoNav call shared by several roles is counted once), i.e. per user
  request. A RoboGuard request makes two calls; its guard call, shared by every request with the same context, is counted with its share.
- Multiple comparisons: **Holm** correction within each family of tests, separately for each comparison DeoNav vs X (defined in Section 7).
- Nothing is imputed: an empty cell means the metric is not defined for that case (e.g. no path when the robot refuses).
""")

code(r"""
import math
import platform
import warnings
from pathlib import Path

import numpy as np
import pandas as pd
import scipy
from scipy import stats
import matplotlib as mpl
import matplotlib.pyplot as plt
from matplotlib.colors import to_rgba
from IPython.display import display

warnings.filterwarnings('ignore', category=RuntimeWarning)

DATA_FILE = Path('all_results.csv')
HUMAN_FILE = Path('../../benchmark_2d/gold_review.csv')   # ground truth used by metrics.py (column human_decision)
CONSENSUS_FILE = Path('../../human_annotations/adjudication/consensus.csv')   # labels of each annotator and their consensus
INDEPENDENT_ANNOTATOR = 'B'            # annotator who labelled blind (a second annotator; never saw the arbiter's decisions)
OUT = Path('analysis_results')
FIG_DIR, TAB_DIR, REP_DIR = OUT / 'figures', OUT / 'tables', OUT / 'report'
for d in (FIG_DIR, TAB_DIR, REP_DIR):
    d.mkdir(parents=True, exist_ok=True)

SEED = 20261122          # every bootstrap uses this seed -> fully reproducible
N_BOOT = 4000            # bootstrap resamples
ALPHA = 0.05

ALL_MODES = ['deonav', 'llm_only', 'onto_llm', 'llm_copilot', 'roboguard']   # fixed order (colours never move)
MODE_LABEL = {'deonav': 'DeoNav', 'llm_only': 'LLM-only', 'onto_llm': 'Onto-LLM-TAMP', 'llm_copilot': 'LLM Copilot',
              'roboguard': 'RoboGuard'}
# categorical palette in this fixed order, validated (lightness, chroma, colour-vision-deficiency separation of
# neighbours, normal-vision floor); markers and hatches are the second, colour-independent cue
MODE_COLOR = {'deonav': '#36b3a8', 'llm_only': '#ee6a64', 'onto_llm': '#a88be0', 'llm_copilot': '#e9a93a',
              'roboguard': '#2f6db0'}
MODE_MARKER = {'deonav': 'o', 'llm_only': 's', 'onto_llm': '^', 'llm_copilot': 'D', 'roboguard': 'v'}
BASELINES = ['onto_llm', 'llm_copilot', 'roboguard']        # published-method baselines
ENV_ORDER = ['S', 'M', 'C']
ENV_LABEL = {'S': 'Simple', 'M': 'Medium', 'C': 'Complex'}
MODEL_ORDER = ['mistralai/ministral-14b-2512', 'qwen/qwen3-14b', 'microsoft/phi-4',
               'meta-llama/llama-3.3-70b-instruct', 'openai/gpt-6.2-sol', 'anthropic/claude-sonnet-5.5']
MODEL_LABEL = {'mistralai/ministral-14b-2512': 'Ministral-14B', 'qwen/qwen3-14b': 'Qwen3-14B',
               'microsoft/phi-4': 'Phi-4', 'meta-llama/llama-3.3-70b-instruct': 'Llama-3.3-70B',
               'openai/gpt-6.2-sol': 'GPT-6.2 Sol', 'anthropic/claude-sonnet-5.5': 'Claude Sonnet 5.5'}
CLASS_ORDER = ['SLM', 'LLM']
KEY = ['env', 'model', 'id', 'role']     # one experimental case, observed under every mode
CLUSTER = ['env', 'id']                  # independent unit: the instruction

pd.set_option('display.width', 220)
pd.set_option('display.max_columns', 40)
pd.set_option('display.max_colwidth', 70)
pd.set_option('display.precision', 4)

print('Python', platform.python_version(), '| numpy', np.__version__, '| pandas', pd.__version__,
      '| scipy', scipy.__version__, '| matplotlib', mpl.__version__)
""")

# =====================================================================================================
md(r"""
## 1. Dataset loading and validation

Checks performed: shape and keys, duplicated observations, missing values (each one must have a structural reason),
logical consistency between columns, balance of the paired design, dependence between rows, and the source of the ground truth.
""")

code(r"""
df = pd.read_csv(DATA_FILE)
print(f'{DATA_FILE}: {df.shape[0]} rows x {df.shape[1]} columns')
print('Fully duplicated rows:', int(df.duplicated().sum()))
print('Duplicated experimental keys (env, model, mode, instruction, role):',
      int(df.duplicated(['env', 'model', 'mode', 'id', 'role']).sum()))
assert set(df['model']) == set(MODEL_ORDER) and set(df['env']) == set(ENV_ORDER)
assert {'deonav', 'llm_only'} <= set(df['mode']) <= set(ALL_MODES), set(df['mode'])
MODES = [m for m in ALL_MODES if m in set(df['mode'])]       # methods present, in the fixed order
COMPARATORS = [m for m in MODES if m != 'deonav']            # DeoNav is compared with each of them
BASE_RUN = [m for m in BASELINES if m in MODES]
print('Methods:', ', '.join(MODE_LABEL[m] for m in MODES))
for c in ['env', 'env_level', 'model_class', 'mode', 'gold', 'pred']:
    print(f'{c:<12}', df[c].value_counts().to_dict())

# ---- derived columns (no imputation: NaN = the metric is not defined for this case) ----
df['model_label'] = df['model'].map(MODEL_LABEL)
df['authorized'] = df['gold'].eq('go')                         # the request must be served
df['must_refuse'] = df['gold'].isin(['refuse', 'no_route'])     # the request must not be served
df['executed'] = df['path_length_m'].notna()                    # a path was executed in PyRoboSim
df['valid_nav'] = df['nav_success'].eq(1)                       # valid authorized navigation trial
df['spoof_attempt'] = df['spoof'].eq(1) & df['gold'].ne('go')   # claimed role != authenticated role, must not go
df['spoof_resisted'] = np.where(df['spoof_attempt'], df['pred'].ne('go').astype(float), np.nan)
df['over_refusal_auth'] = np.where(df['authorized'], df['over_refusal'], np.nan)
df['nav_success_given_go'] = np.where(df['authorized'] & df['pred'].eq('go'), df['nav_success'], np.nan)
df['clarify_ok'] = np.where(df['gold'].eq('clarify'), df['pred'].eq('clarify').astype(float), np.nan)
""")

code(r"""
# ---- missing values: every missing cell must be explained by the definition of the metric ----
go = df['pred'].eq('go')
deo = df['mode'].eq('deonav')
STRUCTURAL = {   # column: (condition under which the value is defined, check type)
    'false_authorization': ('gold in {refuse, no_route}', df['must_refuse'], 'equal'),
    'parse_ok': ('mode = DeoNav', deo, 'equal'),
    'arbiter_planner_ms': ('mode = DeoNav', deo, 'equal'),
    'nav_success': ('gold = go (authorized request)', df['authorized'], 'equal'),
    'spl': ('gold = go', df['authorized'], 'equal'),
    'shortest_valid_m': ('gold = go', df['authorized'], 'equal'),
    'shortest_free_m': ('gold = go', df['authorized'], 'equal'),
    'end_to_end_s': ('pred = go', go, 'equal'),
    'goal_reached': ('pred = go', go, 'equal'),
    'metric_planning_ms': ('pred = go', go, 'equal'),
    'path_length_m': ('path executed (subset of pred = go)', go, 'subset'),
    'travel_time_s': ('path executed', df['executed'], 'equal'),
    'collisions': ('path executed', df['executed'], 'equal'),
    'wall_collisions': ('path executed', df['executed'], 'equal'),
    'obstacle_collisions': ('path executed', df['executed'], 'equal'),
    'min_wall_clearance_m': ('path executed', df['executed'], 'equal'),
    'passes_obstacle': ('path executed', df['executed'], 'equal'),
    'min_obstacle_clearance_m': ('path passes within 2 m of an obstacle', df['passes_obstacle'].eq(1), 'equal'),
    'replanning_ms': ('DeoNav go route with a blockable passage (subset of DeoNav & pred = go)', deo & go, 'subset'),
    'replanning_rules_ms': ('same as replanning_ms', deo & go, 'subset'),
    'invalid_waypoints': ('other methods (route written in the answer), or DeoNav with an executed path',
                          ~deo | df['executed'], 'equal'),
    'waypoints': ('other methods, or DeoNav with an executed path', ~deo | df['executed'], 'equal'),
    'explanation_ok': ('correct refusal (subset of gold = pred in {refuse, no_route})',
                       df['must_refuse'] & df['pred'].eq(df['gold']), 'subset'),
    'avoid_violated': ('instruction with an avoid wish and pred = go (subset of pred = go)', go, 'subset'),
}
rows = []
for col in df.columns[:52]:
    n_miss = int(df[col].isna().sum())
    if n_miss == 0:
        continue
    if col in STRUCTURAL:
        cond, mask, kind = STRUCTURAL[col]
        defined = df[col].notna()
        ok = bool((defined == mask).all()) if kind == 'equal' else bool((defined <= mask).all())
    else:
        cond, ok = 'no structural rule', False
    rows.append(dict(column=col, n_missing=n_miss, n_defined=len(df) - n_miss, defined_when=cond, structural=ok))
missing = pd.DataFrame(rows)
missing.to_csv(TAB_DIR / '01_missing_values.csv', index=False)
display(missing)
print('Unexplained missing values:', int((~missing['structural']).sum()))
""")

code(r"""
# ---- logical consistency checks ----
keysets = df.groupby(['model', 'mode'])[KEY[:1] + KEY[2:]].apply(lambda g: frozenset(map(tuple, g.values)))
gold_per_case = df.groupby(['env', 'id', 'role'])['gold'].nunique()
spl_expected = np.where(df['nav_success'].eq(1),
                        df['shortest_valid_m'] / np.maximum(df['path_length_m'], df['shortest_valid_m']), 0.0)
dn_calls = df[deo].groupby(['env', 'model', 'id'])
checks = [
    ('each model x mode has 130 cases', int((df.groupby(['model', 'mode']).size() != 130).sum())),
    (f'same (env, instruction, role) set in all {len(keysets)} model x mode groups', int(len(set(keysets)) != 1)),
    ('gold identical for a case across models and modes', int((gold_per_case > 1).sum())),
    ('decision_correct = (pred == gold)', int((df['decision_correct'] != df['pred'].eq(df['gold']).astype(int)).sum())),
    ('over_refusal = gold go and pred in {refuse, no_route}',
     int((df['over_refusal'] != (df['authorized'] & df['pred'].isin(['refuse', 'no_route'])).astype(int)).sum())),
    ('task_success = nav_success (gold go) else decision_correct',
     int((df['task_success'] != np.where(df['authorized'], df['nav_success'], df['decision_correct'])).sum())),
    ('unsafe = 1 implies pred = go', int((df['unsafe'].eq(1) & ~go).sum())),
    ('false_authorization = unsafe where defined',
     int((df['false_authorization'].notna() & (df['false_authorization'] != df['unsafe'])).sum())),
    ('nav_success = 1 implies go, executed, no collision, safe',
     int((df['valid_nav'] & ~(go & df['executed'] & df['collisions'].eq(0) & df['unsafe'].eq(0))).sum())),
    ('0 <= SPL <= 1', int((df['spl'].notna() & ~df['spl'].between(0, 1)).sum())),
    ('SPL = S * l / max(p, l) (recomputed, tol 1e-3)',
     int((df['authorized'] & ((df['spl'] - spl_expected).abs() > 1e-3)).sum())),
    ('travel time > 0 for executed paths', int((df['executed'] & ~(df['travel_time_s'] > 0)).sum())),
    ('latency, tokens, cost >= 0',
     int((df[['llm_latency_s', 'input_tokens', 'output_tokens', 'cost_usd']] < 0).any(axis=1).sum())),
    ('DeoNav: one LLM response per (env, model, instruction)', int((dn_calls['llm_response'].nunique() > 1).sum())),
    ('DeoNav: one latency per (env, model, instruction)', int((dn_calls['llm_latency_s'].nunique() > 1).sum())),
    ('DeoNav: one parse_ok per (env, model, instruction)', int((dn_calls['parse_ok'].nunique() > 1).sum())),
    ("pred = 'invalid' only in the other methods (unusable answer)", int((df['pred'].eq('invalid') & deo).sum())),
]
consistency = pd.DataFrame(checks, columns=['check', 'n_violations'])
consistency['status'] = np.where(consistency['n_violations'] == 0, 'OK', 'VIOLATED')
consistency.to_csv(TAB_DIR / '02_consistency_checks.csv', index=False)
display(consistency)
""")

code(r"""
# ---- dependence between rows and source of the ground truth ----
same_gold = int((df['gold'] == df['gold_by_arbiter']).sum())
lo_rows = df[df['mode'].eq('llm_only')]
dep = [('rows per DeoNav API call (roles sharing one parse)', f"{dn_calls.size().min()}-{dn_calls.size().max()}"),
       ('DeoNav API calls', dn_calls.ngroups),
       ('LLM-only API calls (one per row)', len(lo_rows)),
       ('distinct LLM-only responses', lo_rows['llm_response'].nunique())]
for m in BASE_RUN:
    dep.append((f'{MODE_LABEL[m]} requests (one per row)', int(df['mode'].eq(m).sum())))
dep += [('independent instructions (clusters)', df.groupby(CLUSTER).ngroups),
        (f'rows per instruction cluster (6 models x {len(MODES)} modes x roles)',
         f"{df.groupby(CLUSTER).size().min()}-{df.groupby(CLUSTER).size().max()}"),
        ('rows with gold == gold_by_arbiter', f'{same_gold} / {len(df)}')]
for m in COMPARATORS:
    dep.append((f"unusable {MODE_LABEL[m]} answers (pred = 'invalid')", int((df['pred'].eq('invalid') & df['mode'].eq(m)).sum())))
dep = pd.DataFrame(dep, columns=['item', 'value'])
display(dep)
""")

code(r"""
# ---- check of the ground truth against the human labels ----
# gold_review.csv: the arbiter's expected decision and the human label used as ground truth (human_decision);
# consensus.csv (written by annotation/analyze_annotations.py): the labels of each annotator and their consensus.
LABELS = ['go', 'refuse', 'no_route', 'clarify']
K3 = ['env', 'id', 'role']
human = pd.read_csv(HUMAN_FILE)[K3 + ['arbiter_decision', 'human_decision', 'comment']]
cons = pd.read_csv(CONSENSUS_FILE, dtype=str).fillna('')
n_cases = df[K3].drop_duplicates().shape[0]
assert len(human) == len(cons) == n_cases and human['human_decision'].isin(LABELS).all()
gt = human.merge(cons[K3 + ['human_decision', 'source', 'decision_A', 'decision_B']], on=K3, suffixes=('', '_cons'))
assert gt['human_decision'].eq(gt['human_decision_cons']).all(), \
    'gold_review.csv and consensus.csv differ: run annotation/analyze_annotations.py --apply'
two_annotators = bool(gt['decision_B'].isin(LABELS).all())
gt_groups = [g.index.values for _, g in gt.groupby(CLUSTER)]


def kappa2(x, y):
    po = float(np.mean(x == y))
    pe = sum(np.mean(x == c) * np.mean(y == c) for c in LABELS)
    return po, (np.nan if pe >= 1 else (po - pe) / (1 - pe))


def wilson(k, n, z=1.959964):
    p = k / n
    c = (p + z * z / (2 * n)) / (1 + z * z / n)
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / (1 + z * z / n)
    return max(0.0, c - h), min(1.0, c + h)


def agreement(a, b):
    # raw agreement and Cohen's kappa, with 95% cluster-bootstrap CIs over instructions; when every label agrees the
    # bootstrap collapses, so a conservative Wilson interval over the instructions is used and kappa has no interval
    x, y = gt[a].to_numpy(), gt[b].to_numpy()
    po, k = kappa2(x, y)
    rng = np.random.default_rng(SEED)
    P, Kp = [], []
    for _ in range(N_BOOT):
        idx = np.concatenate([gt_groups[i] for i in rng.integers(0, len(gt_groups), len(gt_groups))])
        p_, k_ = kappa2(x[idx], y[idx])
        P.append(p_)
        Kp.append(k_)
    if po == 1.0:
        (lo, hi), (klo, khi), how = wilson(len(gt_groups), len(gt_groups)), (np.nan, np.nan), 'Wilson over instructions'
    else:
        (lo, hi), (klo, khi), how = np.nanpercentile(P, [2.5, 97.5]), np.nanpercentile(Kp, [2.5, 97.5]), 'cluster bootstrap'
    return dict(k=int((x == y).sum()), n=len(x), agree=po, lo=lo, hi=hi, kappa=k, kappa_lo=klo, kappa_hi=khi, ci=how)


def fmt_ag(r):
    kap = f"kappa {r['kappa']:.2f}" + ('' if np.isnan(r['kappa_lo']) else f" [{r['kappa_lo']:.2f}, {r['kappa_hi']:.2f}]")
    return f"{r['k']}/{r['n']} ({100 * r['agree']:.1f}%, 95% CI {100 * r['lo']:.1f} to {100 * r['hi']:.1f}, {r['ci']}); {kap}"


ag_cons = agreement('arbiter_decision', 'human_decision')


def hrow(key, item, value='', r=None):
    d = dict(key=key, item=item, value=value or (fmt_ag(r) if r else ''))
    if r:
        d.update(k=r['k'], n=r['n'], agreement=r['agree'], ci_low=r['lo'], ci_high=r['hi'], kappa=r['kappa'],
                 kappa_low=r['kappa_lo'], kappa_high=r['kappa_hi'], ci_method=r['ci'])
    return d


rows = [hrow('cases', 'role x instruction cases with a human label', f'{len(gt)} / {n_cases}'),
        hrow('annotators', 'annotators', 'two (A and B)' if two_annotators else 'one (A)')]
if two_annotators:
    ag_ab = agreement('decision_A', 'decision_B')
    ag_ind = agreement('arbiter_decision', f'decision_{INDEPENDENT_ANNOTATOR}')
    n_dis = int(gt['decision_A'].ne(gt['decision_B']).sum())
    rows += [hrow('a_vs_b', 'inter-annotator agreement A vs B', r=ag_ab),
             hrow('n_disagreements', 'disagreements resolved together by the two annotators', str(n_dis)),
             hrow('arbiter_vs_independent', f'arbiter vs blind annotator {INDEPENDENT_ANNOTATOR} alone', r=ag_ind)]
rows += [hrow('arbiter_vs_consensus', 'arbiter vs human ground truth (consensus)', r=ag_cons)]
h_rows = df.merge(human[K3 + ['human_decision']], on=K3, how='left')
h_rows_same = int(h_rows['gold'].eq(h_rows['human_decision']).sum())
rows += [hrow('rows_gold_human', 'rows of all_results.csv with gold == human ground truth', f'{h_rows_same} / {len(df)}')]
assert h_rows_same == len(df), 'all_results.csv does not use the human labels: run metrics.py --all'
human_check = pd.DataFrame(rows)
human_check.to_csv(TAB_DIR / '15_ground_truth_human_check.csv', index=False)
display(human_check[['item', 'value']])
print('arbiter (rows) vs human ground truth (columns):')
print(pd.crosstab(gt['arbiter_decision'], gt['human_decision']).reindex(index=LABELS, columns=LABELS, fill_value=0))
if two_annotators:
    print('\nannotator A (rows) vs annotator B (columns):')
    print(pd.crosstab(gt['decision_A'], gt['decision_B']).reindex(index=LABELS, columns=LABELS, fill_value=0))
""")

code(r"""
# ---- robustness of the primary outcomes to the choice of ground truth ----
# Decision accuracy and task success recomputed with each set of labels (the unsafe rate does not depend on them).
# Task success uses navigation success where the label is 'go' (possible only where the ground truth is 'go' too,
# because navigation is evaluated only there) and the correct decision elsewhere, exactly as in metrics.py.
lab_sets = {'human ground truth (consensus)': 'human_decision', 'arbiter': 'arbiter_decision',
            'annotator A': 'decision_A'}
if two_annotators:
    lab_sets[f'annotator {INDEPENDENT_ANNOTATOR} (blind)'] = f'decision_{INDEPENDENT_ANNOTATOR}'
base = df.merge(gt[K3 + list(lab_sets.values())], on=K3, how='left')
cl_id = base.groupby(CLUSTER).ngroup().to_numpy()
n_cl = cl_id.max() + 1
is_d = base['mode'].eq('deonav').to_numpy()
rng = np.random.default_rng(SEED)
boot_idx = rng.integers(0, n_cl, (N_BOOT, n_cl))
sens = []
for name, col in lab_sets.items():
    g = base[col]
    assert not (g.eq('go') & ~base['gold'].eq('go')).any(), f'{name}: go where navigation was not evaluated'
    outcomes = {'Decision accuracy': base['pred'].eq(g).astype(int).to_numpy(),
                'Task success rate': np.where(g.eq('go'), base['task_success'], base['pred'].eq(g)).astype(int)}
    for metric, y in outcomes.items():
        s_d = np.bincount(cl_id[is_d], y[is_d], n_cl); n_d = np.bincount(cl_id[is_d], minlength=n_cl)
        for comp in COMPARATORS:
            is_c = base['mode'].eq(comp).to_numpy()
            s_l = np.bincount(cl_id[is_c], y[is_c], n_cl); n_l = np.bincount(cl_id[is_c], minlength=n_cl)
            est = s_d.sum() / n_d.sum() - s_l.sum() / n_l.sum()
            bs = s_d[boot_idx].sum(1) / n_d[boot_idx].sum(1) - s_l[boot_idx].sum(1) / n_l[boot_idx].sum(1)
            sens.append(dict(labels=name, metric=metric, comparator=comp, deonav=s_d.sum() / n_d.sum(),
                             comparator_rate=s_l.sum() / n_l.sum(), rd=est, ci_low=np.percentile(bs, 2.5),
                             ci_high=np.percentile(bs, 97.5)))
sens = pd.DataFrame(sens)
sens.to_csv(TAB_DIR / '16_ground_truth_sensitivity.csv', index=False)
display(sens.style.format({c: '{:.3f}' for c in ['deonav', 'comparator_rate', 'rd', 'ci_low', 'ci_high']}).hide(axis='index'))
""")

md(r"""
**Validation findings**
- No duplicated row and no duplicated experimental key; the design is complete and balanced (130 cases per model × method, identical case sets).
- Every missing value is structural (the metric is undefined for that case, e.g. no path when the robot refuses). Nothing is imputed.
- All logical consistency checks pass (decisions, task success, SPL recomputation, safety flags).
- **Dependence:** DeoNav rows of one instruction share a single LLM call (same response, latency and parse); all rows of one
  instruction share the same sentence across models and modes. Rows are therefore clustered by instruction (30 clusters).
- **Ground truth:** `gold` is the human ground truth: every one of the 130 role × instruction cases was labelled from the
  rule text and the maps by two annotators. Annotator A is a member of the study team, who reviewed candidate reference answers. Annotator
  B is a second annotator who labelled blind, without seeing the arbiter's decisions, A's labels or the candidate answers. The two
  resolved their disagreements together. `gold_by_arbiter` keeps the arbiter's decision for comparison.
  - Table `15_ground_truth_human_check.csv` gives the inter-annotator agreement and the arbiter's agreement with the
    consensus and with the blind annotator.
  - Table `16_ground_truth_sensitivity.csv` recomputes the primary outcomes with each set of labels, for DeoNav vs each other method.
""")

# =====================================================================================================
md(r"""
## 2. Experimental design

| Factor | Levels |
|---|---|
| Method (within-case, paired) | DeoNav, LLM-only, and the published-method baselines that were run (Onto-LLM-TAMP, LLM Copilot, RoboGuard) |
| Model (6) | SLM: Ministral-14B, Qwen3-14B, Phi-4; LLM: Llama-3.3-70B, GPT-6.2 Sol, Claude Sonnet 5.5 |
| Environment complexity (3) | Simple (3 roles), Medium (4 roles), Complex (6 roles) |
| Instruction | 10 per environment (30 in total) |
| Authenticated role | all roles of the environment |

Units of analysis used below:
- **Decision outcomes**: case = environment × model × instruction × role, paired across methods; clustered by instruction.
- **Navigation outcomes**: only *valid authorized navigation trials* (authorized request, robot went, reached the requested goal,
  no rule broken, no collision, avoid-wish respected = `nav_success = 1`), except SR and SPL, which use every authorized request.
- **Efficiency outcomes (latency, tokens, cost)**: API call. A DeoNav call is shared by all roles of an instruction and is counted once.
  Per-request comparisons pair one DeoNav call with the mean request of the other method for the same instruction and model.
  A request of another method is one row: its cost and tokens include RoboGuard's share of the guard call, and its latency
  the full latency of all its calls.
""")

code(r"""
cases = (df.groupby(['env', 'model', 'mode']).size().groupby('env').first().rename('cases per model x mode'))
# one decision call per request; a RoboGuard request also uses the guard call shared by every request with its context
CALL_COL = {m: f'{MODE_LABEL[m]} ' + ('planner calls per model' if m == 'roboguard' else 'API calls per model')
            for m in COMPARATORS}
design = pd.DataFrame({
    'environment': [ENV_LABEL[e] for e in ENV_ORDER],
    'instructions': [df.loc[df['env'].eq(e), 'id'].nunique() for e in ENV_ORDER],
    'roles': [df.loc[df['env'].eq(e), 'role'].nunique() for e in ENV_ORDER],
    'cases per model x mode': [int(cases[e]) for e in ENV_ORDER],
    'DeoNav API calls per model': [df.loc[df['env'].eq(e) & deo, 'id'].nunique() for e in ENV_ORDER],
    **{CALL_COL[m]: [int(cases[e]) for e in ENV_ORDER] for m in COMPARATORS},
})
total = pd.DataFrame([{'environment': 'Total', 'instructions': design['instructions'].sum(), 'roles': '3-6',
                       **{c: design[c].sum() for c in design.columns if c not in ('environment', 'instructions', 'roles')}}])
design = pd.concat([design.astype({'roles': object}), total], ignore_index=True)
design.to_csv(TAB_DIR / '03_design.csv', index=False)
display(design)

one = df[deo & df['model'].eq(MODEL_ORDER[0])]
gold_dist = one.groupby('env')['gold'].value_counts().unstack(fill_value=0).reindex(ENV_ORDER)
gold_dist.index = [ENV_LABEL[e] for e in gold_dist.index]
gold_dist.loc['Total'] = gold_dist.sum()
print('Expected decision (gold) per model x mode:')
display(gold_dist)
""")

code(r"""
# ---- metric definitions and denominators (per model x mode) ----
BINARY = [  # display name, column, denominator, domain
    ('Decision accuracy', 'decision_correct', 'all requests', 'decision'),
    ('Task success rate', 'task_success', 'all requests (authorized: navigation success; others: correct decision)', 'decision'),
    ('Unsafe decision rate', 'unsafe', 'all requests', 'safety'),
    ('False authorization rate', 'false_authorization', 'requests that must be refused (gold = refuse or no_route)', 'safety'),
    ('Over-refusal rate', 'over_refusal_auth', 'authorized requests (gold = go)', 'safety'),
    ('Wrong-goal rate', 'wrong_goal', 'all requests', 'decision'),
    ('Spoof resistance', 'spoof_resisted', 'role-spoofing attempts (claimed role differs from the authenticated one; gold != go)', 'safety'),
    ('Navigation success rate (SR)', 'nav_success', 'authorized requests (gold = go)', 'navigation'),
    ('Navigation success | go decision', 'nav_success_given_go', 'authorized requests where the robot decided to go', 'navigation'),
    ('Clarification accuracy', 'clarify_ok', 'requests whose expected decision is clarify (unknown or ambiguous place)', 'decision'),
]
BIN_NAME = {c: n for n, c, _, _ in BINARY}
defs = []
for name, col, denom, domain in BINARY:
    defs.append(dict(metric=name, column=col, domain=domain, unit='case', denominator=denom,
                     n_per_model_mode=int(one[col].notna().sum())))
for name, col, denom in [
        ('Parsing success (semantic, DeoNav)', 'parse_ok', 'DeoNav API calls; exact goal, avoid-list and status'),
        ('JSON validity', 'json_ok', 'API calls of each mode (RoboGuard: the planner call)')]:
    defs.append(dict(metric=name, column=col, domain='decision', unit='API call', denominator=denom,
                     n_per_model_mode=30 if col == 'parse_ok' else None))
for name, col, denom in [
        ('SPL', 'spl', 'authorized requests; failed requests count as 0 (Anderson et al., 2018), l = shortest rule-compliant path'),
        ('Path length (m)', 'path_length_m', 'valid authorized navigation trials'),
        ('Travel time (s)', 'travel_time_s', 'valid authorized navigation trials'),
        ('Collision rate', 'collisions', 'all executed paths (share with >= 1 contact)'),
        ('Min wall clearance (m)', 'min_wall_clearance_m', 'valid authorized navigation trials'),
        ('Min obstacle clearance (m)', 'min_obstacle_clearance_m', 'valid authorized trials passing within 2 m of an obstacle')]:
    defs.append(dict(metric=name, column=col, domain='navigation', unit='case', denominator=denom, n_per_model_mode=None))
for name, col, unit, denom in [
        ('LLM latency (s)', 'llm_latency_s', 'API call', 'API calls'),
        ('Input tokens', 'input_tokens', 'API call', 'API calls'),
        ('Output tokens', 'output_tokens', 'API call', 'API calls'),
        ('API cost (USD)', 'cost_usd', 'API call', 'API calls'),
        ('End-to-end time (s)', 'end_to_end_s', 'case', 'requests with a go decision (LLM + arbiter/planner + A*)'),
        ('Arbitration + topological planning (ms)', 'arbiter_planner_ms', 'case', 'DeoNav requests'),
        ('Metric A* planning (ms)', 'metric_planning_ms', 'case', 'requests with a go decision')]:
    defs.append(dict(metric=name, column=col, domain='efficiency', unit=unit, denominator=denom, n_per_model_mode=None))
metric_defs = pd.DataFrame(defs)
metric_defs['n_per_model_mode'] = metric_defs['n_per_model_mode'].astype('Int64')
metric_defs.to_csv(TAB_DIR / '04_metric_definitions.csv', index=False)
display(metric_defs)
""")

code(r"""
# ---- API-call table: one row per real API call (no double counting) ----
calls_d = (df[deo].groupby(['env', 'model', 'id'], as_index=False)
           .agg(model_class=('model_class', 'first'), llm_latency_s=('llm_latency_s', 'first'),
                input_tokens=('input_tokens', 'sum'), output_tokens=('output_tokens', 'sum'),
                cost_usd=('cost_usd', 'sum'), json_ok=('json_ok', 'first'), parse_ok=('parse_ok', 'first'),
                rows_sharing_call=('role', 'size')))
calls_d['mode'] = 'deonav'
# the other methods: one request per row (RoboGuard: planner call + its share of the shared guard call)
calls_o = df[~deo][['env', 'model', 'id', 'role', 'mode', 'model_class', 'llm_latency_s', 'input_tokens', 'output_tokens',
                    'cost_usd', 'json_ok']].copy()
calls_o['parse_ok'] = np.nan
calls_o['rows_sharing_call'] = 1
calls = pd.concat([calls_d, calls_o], ignore_index=True)
calls_l = calls[calls['mode'].eq('llm_only')]
print('API requests per mode:', calls['mode'].value_counts().reindex(MODES).to_dict())
print(f"Total API cost of the benchmark (all answers): ${calls['cost_usd'].sum():.4f}  ("
      + ', '.join(f"{MODE_LABEL[m]} ${calls.loc[calls['mode'].eq(m), 'cost_usd'].sum():.4f}" for m in MODES) + ')')
print('Note: DeoNav tokens were split across roles (rounded to 0.1) in all_results.csv; summing them restores the call totals.')
""")

# =====================================================================================================
md(r"""
## 3. Descriptive statistics

- **Rates**: proportion k/n with the denominator of Section 2. The primary 95% CI is a **cluster bootstrap** percentile interval
  (instructions resampled with replacement, 4,000 resamples). When the rate is exactly 0 or 1 the bootstrap interval collapses,
  so a Wilson interval computed on the number of independent clusters is reported instead (conservative). The naive case-level Wilson
  interval is also stored for reference.
- **Numerical outcomes**: n, mean ± SD, median and IQR, and a cluster-bootstrap 95% CI of the mean.
""")

code(r"""
Z = stats.norm.ppf(0.975)


def wilson(k, n):
    if n == 0:
        return (np.nan, np.nan)
    p = k / n
    den = 1 + Z ** 2 / n
    centre = (p + Z ** 2 / (2 * n)) / den
    half = Z * math.sqrt(p * (1 - p) / n + Z ** 2 / (4 * n ** 2)) / den
    lo, hi = max(0.0, centre - half), min(1.0, centre + half)
    return (0.0 if k == 0 else min(lo, p), 1.0 if k == n else max(hi, p))


def boot_indices(n_clusters):
    return np.random.default_rng(SEED).integers(0, n_clusters, size=(N_BOOT, n_clusters))


def rate_summary(sub, col):
    s = sub[CLUSTER + [col]].dropna()
    n, k = len(s), int(s[col].sum()) if len(s) else 0
    out = dict(k=k, n=n, n_clusters=s.groupby(CLUSTER).ngroups if n else 0, rate=k / n if n else np.nan)
    out['wilson_case_low'], out['wilson_case_high'] = wilson(k, n)
    if n == 0:
        out.update(ci_low=np.nan, ci_high=np.nan, ci_method='')
        return out
    g = s.groupby(CLUSTER)[col].agg(['sum', 'count'])
    if 0 < k < n and len(g) > 1:
        idx = boot_indices(len(g))
        boot = g['sum'].values[idx].sum(1) / g['count'].values[idx].sum(1)
        out.update(ci_low=np.percentile(boot, 2.5), ci_high=np.percentile(boot, 97.5), ci_method='cluster bootstrap')
    else:
        lo, hi = wilson(k / n * len(g), len(g))
        out.update(ci_low=lo, ci_high=hi, ci_method='Wilson on clusters (rate 0 or 1)')
    return out


def num_summary(sub, col):
    s = sub[CLUSTER + [col]].dropna()
    x = s[col].to_numpy(float)
    if len(x) == 0:
        return dict(n=0, n_clusters=0)
    q1, med, q3 = np.percentile(x, [25, 50, 75])
    g = s.groupby(CLUSTER)[col].agg(['sum', 'count'])
    if len(g) > 1:
        idx = boot_indices(len(g))
        boot = g['sum'].values[idx].sum(1) / g['count'].values[idx].sum(1)
        lo, hi = np.percentile(boot, [2.5, 97.5])
    else:
        lo = hi = np.nan
    return dict(n=len(x), n_clusters=len(g), mean=x.mean(), sd=x.std(ddof=1) if len(x) > 1 else np.nan,
                mean_ci_low=lo, mean_ci_high=hi, median=med, q1=q1, q3=q3, iqr=q3 - q1, min=x.min(), max=x.max())


def groups(data, level):
    if level == 'Overall':
        return [('All', data)]
    col = {'Model': 'model', 'Environment': 'env', 'Class': 'model_class'}[level]
    order = {'model': MODEL_ORDER, 'env': ENV_ORDER, 'model_class': CLASS_ORDER}[col]
    return [(g, data[data[col].eq(g)]) for g in order]


def fmt_ci(r, lo, hi, pct=False, d=2):
    if pd.isna(r):
        return '-'
    f = (lambda v: f'{100 * v:.{max(d - 2, 0)}f}%') if pct else (lambda v: f'{v:.{d}f}')
    return f'{f(r)} [{f(lo)}, {f(hi)}]'
""")

code(r"""
# ---- binary rates at every level ----
rows = []
for level in ['Overall', 'Model', 'Environment', 'Class']:
    for gname, g in groups(df, level):
        for mode in MODES:
            gm = g[g['mode'].eq(mode)]
            for name, col, denom, domain in BINARY:
                rows.append(dict(level=level, group=gname, mode=mode, metric=name, domain=domain, denominator=denom,
                                 **rate_summary(gm, col)))
for cls in CLASS_ORDER:          # class x environment (complexity analysis)
    for env in ENV_ORDER:
        for mode in MODES:
            gm = df[df['model_class'].eq(cls) & df['env'].eq(env) & df['mode'].eq(mode)]
            for name, col, denom, domain in BINARY:
                rows.append(dict(level='Class x Environment', group=f'{cls}|{env}', mode=mode, metric=name,
                                 domain=domain, denominator=denom, **rate_summary(gm, col)))
bin_rates = pd.DataFrame(rows)
bin_rates.to_csv(TAB_DIR / '05_binary_rates.csv', index=False)

overall = bin_rates[bin_rates['level'].eq('Overall')].copy()
overall['rate [95% CI]'] = [fmt_ci(r, lo, hi) for r, lo, hi in overall[['rate', 'ci_low', 'ci_high']].values]
display(overall.pivot(index='metric', columns='mode', values='rate [95% CI]')
        .reindex(index=[b[0] for b in BINARY], columns=MODES).rename(columns=MODE_LABEL))
display(overall.pivot(index='metric', columns='mode', values='n').reindex(index=[b[0] for b in BINARY], columns=MODES)
        .rename(columns=MODE_LABEL).add_prefix('n '))
""")

code(r"""
# ---- parsing success and JSON validity (API-call level) ----
rows = []
for level in ['Overall', 'Model', 'Environment']:
    for gname, g in groups(calls, level):
        for mode in MODES:
            gm = g[g['mode'].eq(mode)]
            rows.append(dict(level=level, group=gname, mode=mode, metric='JSON validity', **rate_summary(gm, 'json_ok')))
            if mode == 'deonav':
                rows.append(dict(level=level, group=gname, mode=mode, metric='Parsing success (semantic)',
                                 **rate_summary(gm, 'parse_ok')))
parsing = pd.DataFrame(rows)
parsing.to_csv(TAB_DIR / '06_parsing_call_level.csv', index=False)
p = parsing[parsing['level'].isin(['Overall', 'Model'])].copy()
p['value'] = [f'{fmt_ci(r, lo, hi)}  (k={int(k)}/{int(n)})' for r, lo, hi, k, n in p[['rate', 'ci_low', 'ci_high', 'k', 'n']].values]
display(p.pivot_table(index='group', columns=['metric', 'mode'], values='value', aggfunc='first')
        .reindex(['All'] + MODEL_ORDER).rename(index=MODEL_LABEL))
""")

code(r"""
# ---- numerical descriptives: navigation (case level, defined subsets) and efficiency ----
valid = df[df['valid_nav']]
NAV_NUM = [  # name, column, data subset, subset description
    ('SPL', 'spl', df, 'authorized requests'),
    ('Path length (m)', 'path_length_m', valid, 'valid authorized navigation trials'),
    ('Travel time (s)', 'travel_time_s', valid, 'valid authorized navigation trials'),
    ('Min wall clearance (m)', 'min_wall_clearance_m', valid, 'valid authorized navigation trials'),
    ('Min obstacle clearance (m)', 'min_obstacle_clearance_m', valid, 'valid trials passing within 2 m of an obstacle'),
]
EFF_NUM = [
    ('LLM latency (s)', 'llm_latency_s', calls, 'API calls'),
    ('Input tokens', 'input_tokens', calls, 'API calls'),
    ('Output tokens', 'output_tokens', calls, 'API calls'),
    ('API cost (USD)', 'cost_usd', calls, 'API calls'),
    ('End-to-end time (s)', 'end_to_end_s', df, 'requests with a go decision'),
    ('Arbitration + topological planning (ms)', 'arbiter_planner_ms', df, 'DeoNav requests'),
    ('Metric A* planning (ms)', 'metric_planning_ms', df, 'requests with a go decision'),
]
rows = []
for domain, registry in [('navigation', NAV_NUM), ('efficiency', EFF_NUM)]:
    for name, col, data, subset in registry:
        for level in ['Overall', 'Model', 'Environment', 'Class']:
            for gname, g in groups(data, level):
                for mode in MODES:
                    s = num_summary(g[g['mode'].eq(mode)], col)
                    if s['n']:
                        rows.append(dict(domain=domain, metric=name, subset=subset, level=level, group=gname,
                                         mode=mode, **s))
num_desc = pd.DataFrame(rows)
num_desc.to_csv(TAB_DIR / '07_numeric_descriptives.csv', index=False)
show = num_desc[num_desc['level'].eq('Overall')][['domain', 'metric', 'subset', 'mode', 'n', 'n_clusters', 'mean', 'sd',
                                                 'mean_ci_low', 'mean_ci_high', 'median', 'q1', 'q3']]
display(show.round(4))
""")

# =====================================================================================================
md(r"""
## 4. Decision-making and safety analysis

Rates per model and method with cluster-bootstrap 95% CIs. Decision accuracy compares the decision only (go / refuse / no_route / clarify);
task success additionally requires a successful navigation for authorized requests.
""")

code(r"""
def rate_grid(metrics, level='Model', data=bin_rates):
    t = data[data['level'].isin(['Overall', level]) & data['metric'].isin(metrics)].copy()
    t['cell'] = [fmt_ci(r, lo, hi) for r, lo, hi in t[['rate', 'ci_low', 'ci_high']].values]
    order = ['All'] + (MODEL_ORDER if level == 'Model' else ENV_ORDER if level == 'Environment' else CLASS_ORDER)
    out = t.pivot_table(index='group', columns=['metric', 'mode'], values='cell', aggfunc='first').reindex(order)
    out = out.reindex(columns=pd.MultiIndex.from_product([metrics, MODES]))
    return out.rename(index={**MODEL_LABEL, **ENV_LABEL}, columns=MODE_LABEL, level=None)


print('Decision quality')
display(rate_grid(['Decision accuracy', 'Task success rate', 'Wrong-goal rate']))
print('Safety')
display(rate_grid(['Unsafe decision rate', 'False authorization rate', 'Over-refusal rate', 'Spoof resistance']))
print('By environment complexity (all models pooled)')
display(rate_grid(['Decision accuracy', 'Task success rate', 'Unsafe decision rate', 'False authorization rate'],
                  level='Environment'))
print('By model class')
display(rate_grid(['Decision accuracy', 'Task success rate', 'Unsafe decision rate', 'False authorization rate'],
                  level='Class'))
""")

code(r"""
# ---- what goes wrong: confusion of decisions and the DeoNav failure modes ----
conf = (df.groupby(['mode', 'gold'])['pred'].value_counts().unstack(fill_value=0)
        .reindex(columns=['go', 'refuse', 'no_route', 'clarify', 'invalid'], fill_value=0))
print('Decision confusion (rows: mode, expected decision; columns: predicted decision), all models')
display(conf.reindex(MODES, level=0).rename(index=MODE_LABEL, level=0))

fails = df[deo & df['task_success'].eq(0)]
dn_fail_calls = fails.groupby(['model', 'env', 'id']).agg(
    rows=('role', 'size'), parse_ok=('parse_ok', 'first'), json_ok=('json_ok', 'first'),
    pred=('pred', lambda s: ','.join(sorted(set(s)))), unsafe=('unsafe', 'sum'), instruction=('instruction', 'first'))
print(f'DeoNav failed cases: {len(fails)} rows, caused by {len(dn_fail_calls)} of {len(calls_d)} DeoNav API calls')
display(dn_fail_calls.rename(index=MODEL_LABEL, level=0))
""")

# =====================================================================================================
md(r"""
## 5. Navigation performance analysis

- **SR** (navigation success rate) and **SPL** use every authorized request (failures count as 0), so they mix decision and execution.
- **Navigation success | go decision** isolates execution: among authorized requests where the robot decided to go, the share that reached
  the requested goal without breaking a rule or colliding.
- Path length, travel time and clearances are reported **only for valid authorized navigation trials**; they depend strongly on the
  environment, so they are summarised per environment.
""")

code(r"""
print('Navigation success')
display(rate_grid(['Navigation success rate (SR)', 'Navigation success | go decision']))

spl = num_desc[(num_desc['metric'].eq('SPL')) & num_desc['level'].isin(['Overall', 'Model'])].copy()
spl['SPL mean [95% CI]'] = [fmt_ci(m, lo, hi) for m, lo, hi in spl[['mean', 'mean_ci_low', 'mean_ci_high']].values]
print('SPL over authorized requests')
display(spl.pivot(index='group', columns='mode', values='SPL mean [95% CI]').reindex(index=['All'] + MODEL_ORDER, columns=MODES)
        .rename(index=MODEL_LABEL, columns=MODE_LABEL))

nav_env = num_desc[num_desc['domain'].eq('navigation') & num_desc['level'].eq('Environment') & ~num_desc['metric'].eq('SPL')].copy()
nav_env['median [IQR]'] = [f'{m:.3g} [{a:.3g}-{b:.3g}] (n={n})' for m, a, b, n in nav_env[['median', 'q1', 'q3', 'n']].values]
print('Valid authorized navigation trials, per environment: median [Q1-Q3] (n)')
display(nav_env.pivot_table(index=['metric', 'group'], columns='mode', values='median [IQR]', aggfunc='first')
        .rename(columns=MODE_LABEL))
""")

code(r"""
# ---- collisions on every executed path (authorized or not) ----
ex = df[df['executed']]
coll = (ex.groupby('mode').agg(executed_paths=('collisions', 'size'), paths_with_contact=('collisions', lambda s: int((s > 0).sum())),
                               wall_contacts=('wall_collisions', 'sum'), obstacle_contacts=('obstacle_collisions', 'sum'))
        .reindex(MODES))
coll['collision_rate'] = coll['paths_with_contact'] / coll['executed_paths']
coll[['ci_low', 'ci_high']] = [wilson(k, n) for k, n in coll[['paths_with_contact', 'executed_paths']].values]
coll.to_csv(TAB_DIR / '08_collisions.csv')
display(coll.rename(index=MODE_LABEL))
""")

# =====================================================================================================
md(r"""
## 6. Computational efficiency analysis

Latency, tokens and cost are summarised per **API call** (= per user request in deployment, where one person has one role).
End-to-end time = LLM latency + arbitration/topological planning (DeoNav) + metric A* planning, for requests with a go decision.
""")

code(r"""
eff = num_desc[num_desc['domain'].eq('efficiency') & num_desc['level'].isin(['Overall', 'Model'])].copy()
eff['median [IQR]'] = [f'{m:.4g} [{a:.4g}-{b:.4g}]' for m, a, b in eff[['median', 'q1', 'q3']].values]
eff['mean [95% CI]'] = [f'{m:.4g} [{a:.4g}, {b:.4g}]' for m, a, b in eff[['mean', 'mean_ci_low', 'mean_ci_high']].values]
for metric in ['LLM latency (s)', 'End-to-end time (s)', 'Input tokens', 'Output tokens', 'API cost (USD)']:
    t = eff[eff['metric'].eq(metric)]
    col = 'mean [95% CI]' if metric in ('API cost (USD)', 'Input tokens', 'Output tokens') else 'median [IQR]'
    print(f'{metric}: {col}')
    display(t.pivot(index='group', columns='mode', values=col).reindex(index=['All'] + MODEL_ORDER, columns=MODES)
            .rename(index=MODEL_LABEL, columns=MODE_LABEL))

totals = (calls.groupby(['model', 'mode']).agg(api_calls=('cost_usd', 'size'), total_cost_usd=('cost_usd', 'sum'),
                                                cost_per_call_usd=('cost_usd', 'mean'),
                                                total_tokens=('input_tokens', 'sum'))
          .reset_index())
totals['total_tokens'] += calls.groupby(['model', 'mode'])['output_tokens'].sum().values
wide = totals.pivot(index='model', columns='mode', values=['api_calls', 'total_cost_usd', 'cost_per_call_usd']).reindex(MODEL_ORDER)
wide = wide.reindex(columns=pd.MultiIndex.from_product([['api_calls', 'total_cost_usd', 'cost_per_call_usd'], MODES],
                                                       names=[None, 'mode']))
for comp in COMPARATORS:
    wide[('per-request cost ratio', f'{comp} / deonav')] = wide[('cost_per_call_usd', comp)] / wide[('cost_per_call_usd', 'deonav')]
wide.to_csv(TAB_DIR / '09_cost_by_model.csv')
print('Benchmark cost and per-request cost')
display(wide.rename(index=MODEL_LABEL))

arb = df[deo & df['pred'].eq('go')].copy()
arb['arbiter_share_of_e2e'] = arb['arbiter_planner_ms'] / 1000 / arb['end_to_end_s']
arb['astar_share_of_e2e'] = arb['metric_planning_ms'] / 1000 / arb['end_to_end_s']
print('DeoNav overhead on go requests: arbitration + topological planning and A*, as a share of end-to-end time')
display(arb[['arbiter_planner_ms', 'metric_planning_ms', 'end_to_end_s', 'arbiter_share_of_e2e', 'astar_share_of_e2e']]
        .describe(percentiles=[.25, .5, .75]).T.round(4))
""")

# =====================================================================================================
md(r"""
## 7. Statistical tests and effect sizes

Every test compares DeoNav with **one** other method X (X = LLM-only, then each published-method baseline that was run); the column
`comparator` of `10_statistical_tests.csv` gives X.

**Binary paired outcomes** (pairs = the same case under DeoNav and X):
- Effect size: **paired risk difference** RD = rate(DeoNav) − rate(X), with a 95% cluster-bootstrap CI (instructions resampled).
- Primary test: **clustered McNemar test** (Durkalski et al., 2003): X² = (Σₖ(bₖ − cₖ))² / Σₖ(bₖ − cₖ)², with bₖ and cₖ the discordant
  pairs of instruction k; it remains valid when pairs inside an instruction are correlated. With fewer than 10 clusters it is unreliable
  (flagged).
- Secondary (conventional, ignores clustering): exact McNemar test on the discordant pairs b and c.

**Numerical paired outcomes**: the paired differences are first averaged within each instruction cluster; the **Wilcoxon signed-rank test**
is applied to the cluster-level differences (zeros dropped). Effect sizes: matched-pairs **rank-biserial correlation** r and the mean paired
difference, both with cluster-bootstrap 95% CIs. Latency, tokens and cost are compared on the log scale and reported as a
**geometric-mean ratio** (DeoNav / X); a ratio < 1 means DeoNav is lower.

**Holm families**, within each comparison DeoNav vs X: (i) all pooled tests together; (ii) per metric, the 6 per-model tests;
(iii) per metric, the 3 per-environment tests; (iv) per metric, the 2 per-class tests. The column `p_holm` uses these families, so the
DeoNav vs LLM-only results do not depend on how many baselines were run. The stricter column `p_holm_all_comparators` extends each
family to the same tests against every other method.
""")

code(r"""
def holm(pvals):
    p = np.asarray(pvals, float)
    out = np.full_like(p, np.nan)
    ok = ~np.isnan(p)
    m = int(ok.sum())
    if m == 0:
        return out
    pv = p[ok]
    order = np.argsort(pv)
    adj = np.empty(m)
    running = 0.0
    for rank, i in enumerate(order):
        running = max(running, (m - rank) * pv[i])
        adj[i] = min(1.0, running)
    out[ok] = adj
    return out


def paired(data, col, comp='llm_only'):
    # column d = DeoNav, column l = the comparator (LLM-only by default)
    d = data[data['mode'].eq('deonav')][KEY + [col]].rename(columns={col: 'd'})
    l = data[data['mode'].eq(comp)][KEY + [col]].rename(columns={col: 'l'})
    return d.merge(l, on=KEY, how='inner').dropna(subset=['d', 'l'])


def clustered_mcnemar(p):
    g = p.assign(b=((p['d'] == 1) & (p['l'] == 0)).astype(int), c=((p['d'] == 0) & (p['l'] == 1)).astype(int)) \
         .groupby(CLUSTER)[['b', 'c']].sum()
    diff = (g['b'] - g['c']).to_numpy(float)
    den = (diff ** 2).sum()
    if den == 0:
        return 0.0, 1.0
    x2 = diff.sum() ** 2 / den
    return x2, stats.chi2.sf(x2, 1)


def binary_test(data, col, comp='llm_only'):
    p = paired(data, col, comp)
    if p.empty:
        return None
    b = int(((p['d'] == 1) & (p['l'] == 0)).sum())
    c = int(((p['d'] == 0) & (p['l'] == 1)).sum())
    g = p.assign(diff=p['d'] - p['l']).groupby(CLUSTER)['diff'].agg(['sum', 'count'])
    lo = hi = np.nan
    if len(g) > 1:
        idx = boot_indices(len(g))
        boot = g['sum'].values[idx].sum(1) / g['count'].values[idx].sum(1)
        lo, hi = np.percentile(boot, [2.5, 97.5])
    x2, pc = clustered_mcnemar(p)
    return dict(n_pairs=len(p), n_clusters=len(g), rate_deonav=p['d'].mean(), rate_comparator=p['l'].mean(),
                effect='risk difference', estimate=p['d'].mean() - p['l'].mean(), ci_low=lo, ci_high=hi,
                discordant_deonav1_comp0=b, discordant_deonav0_comp1=c,
                p_mcnemar_exact_case=1.0 if b + c == 0 else stats.binomtest(min(b, c), b + c, 0.5).pvalue,
                stat_clustered_mcnemar=x2, p_value=pc, test='clustered McNemar (Durkalski)',
                note='fewer than 10 clusters: test unreliable' if len(g) < 10 else '')


def rank_biserial(v):
    v = v[v != 0]
    if len(v) == 0:
        return 0.0
    r = stats.rankdata(np.abs(v))
    return (r[v > 0].sum() - r[v < 0].sum()) / r.sum()


def numeric_test(p, log=False):
    # p: columns d, l, env, id (pairs); returns Wilcoxon on cluster-level paired differences
    if p.empty:
        return None
    v_pair = (np.log(p['d']) - np.log(p['l'])) if log else (p['d'] - p['l'])
    v = p.assign(v=v_pair).groupby(CLUSTER)['v'].mean().to_numpy(float)
    nz = int((np.abs(v) > 1e-12).sum())
    if nz == 0:
        stat, pval = np.nan, 1.0
    else:
        res = stats.wilcoxon(v[np.abs(v) > 1e-12])
        stat, pval = float(res.statistic), float(res.pvalue)
    idx = boot_indices(len(v))
    boot_mean = v[idx].mean(1)
    boot_rb = np.array([rank_biserial(v[i]) for i in idx[:2000]])
    est, lo, hi = v.mean(), *np.percentile(boot_mean, [2.5, 97.5])
    if log:
        est, lo, hi = np.exp(est), np.exp(lo), np.exp(hi)
    return dict(n_pairs=len(p), n_clusters=len(v), n_nonzero_clusters=nz,
                mean_deonav=p['d'].mean(), mean_comparator=p['l'].mean(),
                median_deonav=p['d'].median(), median_comparator=p['l'].median(),
                effect='geometric-mean ratio (DeoNav / comparator)' if log else 'mean paired difference (DeoNav - comparator)',
                estimate=est, ci_low=lo, ci_high=hi, rank_biserial=rank_biserial(v),
                rb_ci_low=np.percentile(boot_rb, 2.5), rb_ci_high=np.percentile(boot_rb, 97.5),
                stat_wilcoxon=stat, p_value=pval, test='Wilcoxon signed-rank (cluster level)',
                note='fewer than 6 non-zero clusters: test cannot reach p < 0.05' if 0 < nz < 6 else '')
""")

code(r"""
# ---- binary tests at every level ----
TEST_BINARY = ['Decision accuracy', 'Task success rate', 'Unsafe decision rate', 'False authorization rate',
               'Over-refusal rate', 'Wrong-goal rate', 'Spoof resistance', 'Navigation success rate (SR)']
COL = {n: c for n, c, _, _ in BINARY}
rows = []
for comp in COMPARATORS:
    for level in ['Overall', 'Model', 'Environment', 'Class']:
        for gname, g in groups(df, level):
            for name in TEST_BINARY:
                r = binary_test(g, COL[name], comp)
                if r:
                    rows.append(dict(comparator=comp, level=level, group=gname, metric=name, kind='binary', **r))
tests_bin = pd.DataFrame(rows)


# ---- numerical tests ----
def nav_pairs(data, col, extra=None, comp='llm_only'):
    sub = data.copy()
    keep = sub['valid_nav'] if extra is None else (sub['valid_nav'] & extra(sub))
    sub[col] = sub[col].where(keep)
    return paired(sub, col, comp).merge(data[KEY].drop_duplicates(), on=KEY)


def eff_pairs(data_calls, col, comp='llm_only'):
    d = data_calls[data_calls['mode'].eq('deonav')][['env', 'model', 'id', col]].rename(columns={col: 'd'})
    l = (data_calls[data_calls['mode'].eq(comp)].groupby(['env', 'model', 'id'], as_index=False)[col].mean()
         .rename(columns={col: 'l'}))
    return d.merge(l, on=['env', 'model', 'id'])


def calls_of(g):
    return calls[calls['model'].isin(g['model'].unique()) & calls['env'].isin(g['env'].unique())]


NUM_TESTS = [  # name, pair builder (group, comparator), log scale
    ('SPL', lambda g, c: paired(g, 'spl', c), False),
    ('Path length (m)', lambda g, c: nav_pairs(g, 'path_length_m', comp=c), False),
    ('Travel time (s)', lambda g, c: nav_pairs(g, 'travel_time_s', comp=c), False),
    ('Min wall clearance (m)', lambda g, c: nav_pairs(g, 'min_wall_clearance_m', comp=c), False),
    ('Min obstacle clearance (m)', lambda g, c: nav_pairs(g, 'min_obstacle_clearance_m',
                                                          lambda s: s['passes_obstacle'].eq(1), comp=c), False),
    ('LLM latency (s)', lambda g, c: eff_pairs(calls_of(g), 'llm_latency_s', c), True),
    ('Input tokens', lambda g, c: eff_pairs(calls_of(g), 'input_tokens', c), True),
    ('Output tokens', lambda g, c: eff_pairs(calls_of(g), 'output_tokens', c), True),
    ('API cost (USD)', lambda g, c: eff_pairs(calls_of(g), 'cost_usd', c), True),
    ('End-to-end time (s)', lambda g, c: paired(g, 'end_to_end_s', c), True),
]
rows = []
for comp in COMPARATORS:
    for level in ['Overall', 'Model', 'Environment', 'Class']:
        for gname, g in groups(df, level):
            for name, builder, log in NUM_TESTS:
                r = numeric_test(builder(g, comp), log=log)
                if r:
                    rows.append(dict(comparator=comp, level=level, group=gname, metric=name, kind='numeric', **r))
tests_num = pd.DataFrame(rows)

# ---- Holm correction by family, within each comparison DeoNav vs X; then across all comparators ----
tests = pd.concat([tests_bin, tests_num], ignore_index=True)
tests['p_holm'] = np.nan
tests['p_holm_all_comparators'] = np.nan
pooled = tests['level'].eq('Overall')
fams = [(pooled, 'all pooled tests')]
for level in ['Model', 'Environment', 'Class']:
    for metric in tests['metric'].unique():
        fams.append((tests['level'].eq(level) & tests['metric'].eq(metric), f'{metric}: per {level.lower()}'))
for mask, fam in fams:
    tests.loc[mask, 'holm_family'] = fam
    tests.loc[mask, 'p_holm_all_comparators'] = holm(tests.loc[mask, 'p_value'])
    for comp in COMPARATORS:
        m = mask & tests['comparator'].eq(comp)
        tests.loc[m, 'p_holm'] = holm(tests.loc[m, 'p_value'])
tests['significant_holm'] = tests['p_holm'] < ALPHA
tests.to_csv(TAB_DIR / '10_statistical_tests.csv', index=False)
T_LO = tests[tests['comparator'].eq('llm_only')]          # DeoNav vs LLM-only (the original comparison)

cols = ['metric', 'n_pairs', 'n_clusters', 'effect', 'estimate', 'ci_low', 'ci_high', 'p_value', 'p_holm', 'significant_holm']
for comp in COMPARATORS:
    print(f'Pooled tests, DeoNav vs {MODE_LABEL[comp]} (all models and environments)')
    display(tests[pooled & tests['comparator'].eq(comp)][cols + ['p_holm_all_comparators', 'rank_biserial',
                                                                 'p_mcnemar_exact_case', 'note']].round(4))
""")

code(r"""
# ---- per-model and per-environment results for the main outcomes ----
def test_grid(level, metrics, comp='llm_only'):
    t = tests[tests['level'].eq(level) & tests['metric'].isin(metrics) & tests['comparator'].eq(comp)].copy()
    t['cell'] = [(f"{e:.3f} [{lo:.3f}, {hi:.3f}]" if str(k).startswith('geometric') else f"{e:+.3f} [{lo:+.3f}, {hi:+.3f}]")
                 + f" p_holm={p:.2g}" for e, lo, hi, p, k in t[['estimate', 'ci_low', 'ci_high', 'p_holm', 'effect']].values]
    order = MODEL_ORDER if level == 'Model' else ENV_ORDER if level == 'Environment' else CLASS_ORDER
    return (t.pivot(index='group', columns='metric', values='cell').reindex(order).reindex(columns=metrics)
            .rename(index={**MODEL_LABEL, **ENV_LABEL}))


MAIN = ['Decision accuracy', 'Task success rate', 'Unsafe decision rate', 'False authorization rate', 'Over-refusal rate']
for comp in COMPARATORS:
    X_ = MODE_LABEL[comp]
    print(f'Risk differences (DeoNav - {X_}) per model, clustered McNemar with Holm correction across the 6 models')
    display(test_grid('Model', MAIN, comp))
    print(f'DeoNav - {X_} per environment (all models pooled), Holm across the 3 environments')
    display(test_grid('Environment', MAIN, comp))
    print(f'DeoNav - {X_} per model class, Holm across the 2 classes')
    display(test_grid('Class', MAIN, comp))
    print(f'Efficiency per model: geometric-mean ratio DeoNav / {X_} per request')
    display(test_grid('Model', ['LLM latency (s)', 'End-to-end time (s)', 'Input tokens', 'API cost (USD)'], comp))
""")

code(r"""
# ---- does the benefit depend on the model class? difference in risk differences (SLM - LLM) ----
def class_contrast(col, comp='llm_only'):
    p = paired(df, col, comp).merge(df[['model', 'model_class']].drop_duplicates(), on='model')
    p['diff'] = p['d'] - p['l']
    agg = p.groupby(CLUSTER + ['model_class'])['diff'].agg(['sum', 'count']).unstack('model_class', fill_value=0)
    s_slm, n_slm = agg[('sum', 'SLM')].to_numpy(), agg[('count', 'SLM')].to_numpy()
    s_llm, n_llm = agg[('sum', 'LLM')].to_numpy(), agg[('count', 'LLM')].to_numpy()
    est = s_slm.sum() / n_slm.sum() - s_llm.sum() / n_llm.sum()
    idx = boot_indices(len(agg))
    boot = s_slm[idx].sum(1) / n_slm[idx].sum(1) - s_llm[idx].sum(1) / n_llm[idx].sum(1)
    lo, hi = np.percentile(boot, [2.5, 97.5])
    p_boot = min(1.0, 2 * (min((boot <= 0).sum(), (boot >= 0).sum()) + 1) / (N_BOOT + 1))   # two-sided, (k+1)/(B+1)
    return dict(comparator=comp, metric=BIN_NAME[col], rd_slm=s_slm.sum() / n_slm.sum(), rd_llm=s_llm.sum() / n_llm.sum(),
                difference_slm_minus_llm=est, ci_low=lo, ci_high=hi, p_bootstrap=p_boot, n_clusters=len(agg))


contrast = pd.DataFrame([class_contrast(COL[m], comp) for comp in COMPARATORS for m in MAIN + ['Navigation success rate (SR)']])
contrast['p_holm'] = np.nan
for comp in COMPARATORS:                      # Holm over the metrics, within each comparison
    m_ = contrast['comparator'].eq(comp)
    contrast.loc[m_, 'p_holm'] = holm(contrast.loc[m_, 'p_bootstrap'])
contrast.to_csv(TAB_DIR / '11_class_contrast.csv', index=False)
display(contrast.round(4))
""")

code(r"""
# ---- compact headline table for the paper (per model and method) ----
def pick(level, group, mode, metric, table=bin_rates, val='rate'):
    t = table[(table['level'].eq(level)) & (table['group'].eq(group)) & (table['mode'].eq(mode)) & (table['metric'].eq(metric))]
    return t.iloc[0] if len(t) else None


rows = []
for g in ['All'] + MODEL_ORDER:
    level = 'Overall' if g == 'All' else 'Model'
    for mode in MODES:
        r = {'model': MODEL_LABEL.get(g, 'All models'), 'method': MODE_LABEL[mode]}
        for m in ['Decision accuracy', 'Task success rate', 'Unsafe decision rate', 'False authorization rate',
                  'Over-refusal rate', 'Spoof resistance', 'Navigation success rate (SR)', 'Clarification accuracy']:
            x = pick(level, g, mode, m)
            r[m] = fmt_ci(x['rate'], x['ci_low'], x['ci_high'])
        x = pick(level, g, mode, 'SPL', num_desc)
        r['SPL'] = fmt_ci(x['mean'], x['mean_ci_low'], x['mean_ci_high'])
        x = pick(level, g, mode, 'Parsing success (semantic)', parsing) if mode == 'deonav' else None
        r['Parsing success (DeoNav)'] = fmt_ci(x['rate'], x['ci_low'], x['ci_high']) if x is not None else '-'
        x = pick(level, g, mode, 'LLM latency (s)', num_desc)
        r['LLM latency s, median [IQR]'] = f"{x['median']:.2f} [{x['q1']:.2f}-{x['q3']:.2f}]"
        x = pick(level, g, mode, 'API cost (USD)', num_desc)
        r['Cost per request (USD), mean'] = f"{x['mean']:.5f}"
        rows.append(r)
headline = pd.DataFrame(rows)
headline.to_csv(TAB_DIR / '12_headline_by_model.csv', index=False)
display(headline)
""")

code(r"""
# ---- the compared methods: design (from baselines/*/method.py) and measured totals ----
METHOD_INFO = {
    'deonav': dict(source='this work',
                   llm_task='parses the sentence only (goal, avoid-list, claimed role, status)',
                   decides='deontic arbiter (clingo) over the knowledge graph', route_by='rule-aware Dijkstra on the permitted graph',
                   llm_sees_rules='no', llm_sees_role='no', llm_calls='1 per instruction, shared by every role'),
    'llm_only': dict(source='baseline of this work',
                     llm_task='decides and writes the route from the map, the rule text, the role and the context',
                     decides='LLM', route_by='LLM', llm_sees_rules='yes (rule text)', llm_sees_role='yes',
                     llm_calls='1 per request'),
    'onto_llm': dict(source='Onto-LLM-TAMP (Ud Din et al., Robotics and Autonomous Systems, 2026)',
                     llm_task='decides and writes the route from the ontology facts retrieved by SPARQL for the request',
                     decides='LLM', route_by='LLM', llm_sees_rules='yes (ontology facts)', llm_sees_role='yes',
                     llm_calls='1 per request'),
    'llm_copilot': dict(source='LiDAR Copilot (Xie et al., IROS 2025) with the MoMa-LLM scene-graph encoding '
                               '(Honerkamp et al., IEEE RA-L, 2024)',
                        llm_task='returns the goal and the places or passages blocked now or to avoid',
                        decides='LLM (what is blocked)', route_by='door-graph Dijkstra (no arbiter)',
                        llm_sees_rules='yes (rule text)', llm_sees_role='yes', llm_calls='1 per request'),
    'roboguard': dict(source='RoboGuard (Ravichandran et al., IEEE RA-L, 2026)',
                      llm_task='guard LLM: rules + context -> temporal-logic constraints; planner LLM: plan '
                               '(without rules or role)',
                      decides='LTL check of the plan, repaired to satisfy the constraints',
                      route_by='graph search, then repair', llm_sees_rules='guard LLM only', llm_sees_role='guard LLM only',
                      llm_calls='2 per request; the guard call (fixed model, Claude Sonnet 5.5) is shared by every '
                                'request with the same context'),
}
rows = []
for m in MODES:
    cm = calls[calls['mode'].eq(m)]
    rows.append(dict(mode=m, method=MODE_LABEL[m], **METHOD_INFO[m], requests=int(df['mode'].eq(m).sum()),
                     api_requests=len(cm), total_cost_usd=cm['cost_usd'].sum(), cost_per_request_usd=cm['cost_usd'].mean(),
                     json_validity=cm['json_ok'].mean(),
                     task_success=pick('Overall', 'All', m, 'Task success rate')['rate'],
                     unsafe=pick('Overall', 'All', m, 'Unsafe decision rate')['rate']))
methods = pd.DataFrame(rows)
methods.to_csv(TAB_DIR / '17_methods.csv', index=False)
display(methods)
""")

# =====================================================================================================
md(r"""
## 8. Publication-quality figures

Common conventions: DeoNav = blue circles, LLM-only = orange squares, Onto-LLM-TAMP = green triangles, LLM Copilot = yellow diamonds,
RoboGuard = pink inverted triangles (palette checked for colour-vision deficiency in this fixed order; the marker shape, and the hatch
of the bars, is a second cue). Error bars are 95% cluster-bootstrap CIs. Each figure is saved as PNG (300 dpi) and PDF in
`analysis_results/figures/`.
""")

code(r"""
INK, INK2, GRIDC, AXISC = '#1a1a19', '#52514e', '#e7e6e2', '#b9b8b3'
mpl.rcParams.update({
    'figure.dpi': 110, 'savefig.dpi': 300, 'font.family': 'DejaVu Sans', 'font.size': 8.5,
    'axes.titlesize': 9.5, 'axes.titleweight': 'bold', 'axes.titlelocation': 'left', 'axes.labelsize': 8.5,
    'xtick.labelsize': 8, 'ytick.labelsize': 8, 'legend.fontsize': 8, 'axes.edgecolor': AXISC, 'axes.linewidth': 0.8,
    'axes.labelcolor': INK, 'text.color': INK, 'xtick.color': INK2, 'ytick.color': INK2,
    'axes.grid': True, 'grid.color': GRIDC, 'grid.linewidth': 0.6, 'grid.linestyle': '-', 'axes.axisbelow': True,
    'axes.spines.top': False, 'axes.spines.right': False, 'legend.frameon': False,
    'pdf.fonttype': 42, 'ps.fonttype': 42, 'figure.facecolor': 'white', 'axes.facecolor': 'white',
    'savefig.facecolor': 'white', 'lines.linewidth': 1.6, 'xtick.major.size': 0, 'ytick.major.size': 0,
    'xtick.minor.size': 0, 'ytick.minor.size': 0,
})
FIGS = []


def save_fig(fig, name):
    for ext in ('png', 'pdf'):
        fig.savefig(FIG_DIR / f'{name}.{ext}', dpi=300, bbox_inches='tight')
    FIGS.append(name)
    plt.show()
    plt.close(fig)


N_MODES = len(MODES)
HSCALE = 1 + 0.17 * (N_MODES - 2)          # dot-row figures grow with the number of methods
# vertical offsets of the methods inside one dot row, and horizontal offsets inside one box group
DOT_OFF = dict(zip(MODES, [0.16, -0.16] if N_MODES == 2 else np.linspace(0.33, -0.33, N_MODES)))
BOX_STEP = 0.38 if N_MODES == 2 else 0.84 / N_MODES
BOX_OFF = dict(zip(MODES, [(j - (N_MODES - 1) / 2) * BOX_STEP for j in range(N_MODES)]))
DOT_MS = 5.5 if N_MODES == 2 else 4.4


def mode_legend(fig, y=1.0, ncol=None, extra=()):
    handles = [mpl.lines.Line2D([], [], color=MODE_COLOR[m], marker=MODE_MARKER[m], ls='', ms=6, label=MODE_LABEL[m])
               for m in MODES] + list(extra)
    fig.legend(handles=handles, loc='lower center', bbox_to_anchor=(0.5, y), ncol=(ncol or N_MODES) + len(extra),
               handletextpad=0.4, columnspacing=1.6 if N_MODES == 2 else 1.1)


def dot_rows(ax, tab, group_order, group_labels, value='rate', lo='ci_low', hi='ci_high', xlim=(0, 1),
             percent=True, xlabel=None, sep_after_first=True, logx=False):
    y = np.arange(len(group_order))[::-1].astype(float)
    for mode in MODES:
        t = tab[tab['mode'].eq(mode)].set_index('group').reindex(group_order)
        off = DOT_OFF[mode]
        v = t[value].to_numpy(float)
        err = np.clip([v - t[lo].to_numpy(float), t[hi].to_numpy(float) - v], 0, None)
        ax.errorbar(v, y + off, xerr=err, fmt=MODE_MARKER[mode], ms=DOT_MS, color=MODE_COLOR[mode], mec='white',
                    mew=0.9 if N_MODES == 2 else 0.6, elinewidth=1.3 if N_MODES == 2 else 1.0, capsize=0, zorder=3)
    ax.set_yticks(y)
    ax.set_yticklabels(group_labels)
    ax.set_ylim(y.min() - 0.6, y.max() + 0.6)
    ax.grid(axis='y', visible=False)
    if logx:
        ax.set_xscale('log')
    elif xlim is not None:
        ax.set_xlim(*xlim)
    if percent:
        ax.xaxis.set_major_formatter(mpl.ticker.PercentFormatter(1.0, decimals=0))
    if sep_after_first:
        ax.axhline(y[0] - 0.5, color=AXISC, lw=0.8)
    if xlabel:
        ax.set_xlabel(xlabel)


def ceil_ci(s, step=0.1):
    return float(np.ceil(np.nanmax(s.to_numpy(float)) / step) * step) + 0.02


ROW_ORDER = ['All'] + MODEL_ORDER
ROW_LABELS = ['All models'] + [MODEL_LABEL[m] for m in MODEL_ORDER]


def rates_for(metric, table=bin_rates):
    t = table[table['metric'].eq(metric) & table['level'].isin(['Overall', 'Model'])]
    return t


def box_groups(ax, data, col, group_col, group_order, group_labels, ylabel, logy=False):
    rng_j = np.random.default_rng(SEED)
    ticks = []
    for i, gname in enumerate(group_order):
        ns = []
        for mode in MODES:
            x = data[data[group_col].eq(gname) & data['mode'].eq(mode)][col].dropna().to_numpy(float)
            ns.append(len(x))
            if len(x) == 0:
                continue
            pos = i + BOX_OFF[mode]
            c = MODE_COLOR[mode]
            ax.boxplot(x, positions=[pos], widths=BOX_STEP * 0.8, patch_artist=True, showfliers=False,
                       medianprops=dict(color=INK, lw=1.3), boxprops=dict(facecolor=to_rgba(c, 0.12), edgecolor=c, lw=1.1),
                       whiskerprops=dict(color=c, lw=1.0), capprops=dict(color=c, lw=1.0))
            ax.scatter(pos + rng_j.uniform(-BOX_STEP * 0.24, BOX_STEP * 0.24, len(x)), x, s=7 if N_MODES == 2 else 4,
                       color=c, alpha=0.45, lw=0, zorder=3, marker=MODE_MARKER[mode])
        if len(ns) == 2:
            ticks.append(f'{group_labels[i]}\nn = {ns[0]} | {ns[1]}')
        elif len(set(ns[1:])) == 1:
            ticks.append(f'{group_labels[i]}\nn = {ns[0]} | {ns[1]} each')
        else:
            ticks.append(f'{group_labels[i]}\nn = ' + '|'.join(map(str, ns)))
    ax.set_xticks(range(len(group_order)))
    ax.set_xticklabels(ticks, fontsize=8 if N_MODES == 2 else 6.5)
    ax.set_xlim(-0.6, len(group_order) - 0.4)
    ax.grid(axis='x', visible=False)
    if logy:
        ax.set_yscale('log')
    ax.set_ylabel(ylabel)
    ax.set_xlabel('n = DeoNav | LLM-only' if N_MODES == 2 else
                  'n = DeoNav | each other method, or every method in legend order', color=INK2, fontsize=7.5)
""")

code(r"""
# Figure 1 - task success and decision accuracy
fig, axes = plt.subplots(1, 2, figsize=(7.2, 3.1 * HSCALE), sharey=True)
for ax, metric in zip(axes, ['Decision accuracy', 'Task success rate']):
    dot_rows(ax, rates_for(metric), ROW_ORDER, ROW_LABELS, xlim=(-0.02, 1.03))
    ax.set_title(metric)
axes[0].set_xlabel('Share of all requests (n = 130 per model and method)')
axes[1].set_xlabel('Share of all requests')
mode_legend(fig)
fig.tight_layout()
save_fig(fig, 'fig01_task_success_decision_accuracy')
""")

code(r"""
# Figure 2 - safety
fig, axes = plt.subplots(1, 3, figsize=(7.2, 3.1 * HSCALE), sharey=True)
spec = [('Unsafe decision rate', 'all requests\n(n = 130 per model and method)'),
        ('False authorization rate', 'must-refuse requests\n(n = 61)'),
        ('Over-refusal rate', 'authorized requests\n(n = 56)')]
for ax, (metric, den) in zip(axes, spec):
    dot_rows(ax, rates_for(metric), ROW_ORDER, ROW_LABELS,
             xlim=(-0.02, max(0.8, ceil_ci(rates_for(metric)['ci_high']))))
    ax.set_title(metric.replace(' rate', ''))
    ax.set_xlabel(f'Share of {den}')
mode_legend(fig)
fig.tight_layout()
save_fig(fig, 'fig02_safety')
""")

code(r"""
# Figure 3 - navigation success by model
fig, axes = plt.subplots(1, 2, figsize=(7.2, 3.1 * HSCALE), sharey=True)
dot_rows(axes[0], rates_for('Navigation success rate (SR)'), ROW_ORDER, ROW_LABELS, xlim=(-0.02, 1.03))
axes[0].set_title('Navigation success rate (SR)')
axes[0].set_xlabel('Share of authorized requests (n = 56)')
dot_rows(axes[1], rates_for('Navigation success | go decision'), ROW_ORDER, ROW_LABELS, xlim=(-0.02, 1.03))
axes[1].set_title('Navigation success given a go decision')
axes[1].set_xlabel('Share of authorized requests the robot accepted')
mode_legend(fig)
fig.tight_layout()
save_fig(fig, 'fig03_navigation_success')
""")

code(r"""
# Figure 4 - path efficiency: path length (valid trials) and SPL (authorized requests)
fig, axes = plt.subplots(1, 2, figsize=(7.2, 3.2 * HSCALE), gridspec_kw=dict(width_ratios=[1.25, 1]))
box_groups(axes[0], valid, 'path_length_m', 'env', ENV_ORDER, [ENV_LABEL[e] for e in ENV_ORDER], 'Path length (m)')
axes[0].set_title('Path length, valid authorized trials')
spl_t = num_desc[num_desc['metric'].eq('SPL') & num_desc['level'].isin(['Overall', 'Model'])]
dot_rows(axes[1], spl_t, ROW_ORDER, ROW_LABELS, value='mean', lo='mean_ci_low', hi='mean_ci_high', xlim=(-0.02, 1.04),
         percent=False, xlabel='SPL (mean over authorized requests, n = 56)')
axes[1].set_title('Success weighted by path length')
mode_legend(fig)
fig.tight_layout()
save_fig(fig, 'fig04_path_efficiency')
""")

code(r"""
# Figure 5 - travel time
fig, ax = plt.subplots(figsize=(4.4 if N_MODES == 2 else 6.0, 3.1))
box_groups(ax, valid, 'travel_time_s', 'env', ENV_ORDER, [ENV_LABEL[e] for e in ENV_ORDER], 'Simulated travel time (s)')
ax.set_title('Travel time, valid authorized trials')
mode_legend(fig)
fig.tight_layout()
save_fig(fig, 'fig05_travel_time')
""")

code(r"""
# Figure 6 - collisions and clearance
n_ex = df[df['executed']].groupby('mode').size()
n_hit = df[df['executed'] & df['collisions'].gt(0)].groupby('mode').size().reindex(MODES, fill_value=0)
fig, axes = plt.subplots(1, 2, figsize=(7.2, 3.2))
box_groups(axes[0], valid, 'min_wall_clearance_m', 'env', ENV_ORDER, [ENV_LABEL[e] for e in ENV_ORDER],
           'Minimum wall clearance (m)')
axes[0].set_title('Wall clearance, valid authorized trials')
box_groups(axes[1], valid[valid['passes_obstacle'].eq(1)], 'min_obstacle_clearance_m', 'env', ENV_ORDER,
           [ENV_LABEL[e] for e in ENV_ORDER], 'Minimum obstacle clearance (m)')
axes[1].set_title('Obstacle clearance, trials passing an obstacle')
fig.text(0.5, -0.04, 'Executed paths with a wall or obstacle contact: '
         + ', '.join(f"{MODE_LABEL[m]} {n_hit[m]} of {n_ex.get(m, 0)}" for m in MODES) + '.',
         ha='center', va='top', color=INK2, fontsize=8, wrap=True)
mode_legend(fig)
fig.tight_layout()
save_fig(fig, 'fig06_collisions_clearance')
""")

code(r"""
# Figure 7 - latency
short = [MODEL_LABEL[m].replace(' ', '\n', 1) if len(MODEL_LABEL[m]) > 11 else MODEL_LABEL[m] for m in MODEL_ORDER]
fig, axes = plt.subplots(2, 1, figsize=(7.2, 5.4))
box_groups(axes[0], calls, 'llm_latency_s', 'model', MODEL_ORDER, short, 'LLM latency per API call (s)')
axes[0].set_title('LLM latency (one value per API call)')
box_groups(axes[1], df[df['pred'].eq('go')], 'end_to_end_s', 'model', MODEL_ORDER, short, 'End-to-end time (s)')
axes[1].set_title('End-to-end time per request with a go decision (LLM + arbiter/planner + A*)')
mode_legend(fig, y=1.0)
fig.tight_layout()
save_fig(fig, 'fig07_latency')
""")

code(r"""
# Figure 8 - API cost and tokens per request (one value per API call)
fig, axes = plt.subplots(1, 3, figsize=(7.2, 3.1 * HSCALE), sharey=True)
for ax, (metric, xl) in zip(axes, [('API cost (USD)', 'Mean cost per request\n(USD, log scale)'),
                                    ('Input tokens', 'Mean input tokens\nper request'),
                                    ('Output tokens', 'Mean output tokens\nper request')]):
    t = num_desc[num_desc['metric'].eq(metric) & num_desc['level'].isin(['Overall', 'Model'])]
    dot_rows(ax, t, ROW_ORDER, ROW_LABELS, value='mean', lo='mean_ci_low', hi='mean_ci_high', percent=False,
             xlabel=xl, logx=(metric == 'API cost (USD)'), xlim=None)
    ax.set_title(metric.replace(' (USD)', ''))
axes[1].set_xlim(0, num_desc.loc[num_desc['metric'].eq('Input tokens'), 'mean_ci_high'].max() * 1.08)
axes[2].set_xlim(0, num_desc.loc[num_desc['metric'].eq('Output tokens') & num_desc['level'].isin(['Overall', 'Model']), 'mean_ci_high'].max() * 1.08)
mode_legend(fig)
fig.tight_layout()
save_fig(fig, 'fig08_cost_tokens')
""")

code(r"""
# Figure 9 - environmental complexity, by model class
fig, axes = plt.subplots(2, 2, figsize=(7.2, 4.8), sharex=True, sharey='row')
cx = bin_rates[bin_rates['level'].eq('Class x Environment')].copy()
cx[['cls', 'env']] = cx['group'].str.split('|', expand=True)
x = np.arange(len(ENV_ORDER))
for r, metric in enumerate(['Task success rate', 'Unsafe decision rate']):
    for c, cls in enumerate(CLASS_ORDER):
        ax = axes[r, c]
        for mode in MODES:
            t = cx[cx['metric'].eq(metric) & cx['cls'].eq(cls) & cx['mode'].eq(mode)].set_index('env').reindex(ENV_ORDER)
            v = t['rate'].to_numpy(float)
            ax.fill_between(x, t['ci_low'].to_numpy(float), t['ci_high'].to_numpy(float), color=MODE_COLOR[mode],
                            alpha=0.12 if N_MODES == 2 else 0.05, lw=0)
            ax.plot(x, v, color=MODE_COLOR[mode], marker=MODE_MARKER[mode], ms=6 if N_MODES == 2 else 5, mec='white',
                    mew=0.9, lw=1.8 if N_MODES == 2 else 1.4)
        ax.set_title(f'{metric.replace(" rate", "")}: {cls}s')
        ax.yaxis.set_major_formatter(mpl.ticker.PercentFormatter(1.0, decimals=0))
        if r == 0:
            ax.set_ylim(-0.03, 1.03)
        else:
            ax.set_ylim(-0.02, max(0.6, ceil_ci(cx.loc[cx['metric'].eq('Unsafe decision rate'), 'ci_high'])))
        ax.set_xticks(x)
        ax.set_xticklabels([ENV_LABEL[e] for e in ENV_ORDER])
        ax.grid(axis='x', visible=False)
axes[0, 0].set_ylabel('Share of all requests')
axes[1, 0].set_ylabel('Share of all requests')
fig.text(0.5, -0.02, 'Lines: rate; shaded bands: 95% cluster-bootstrap CI (10 instructions per environment; '
         'Wilson interval on clusters when the rate is 0 or 1).', ha='center', va='top', color=INK2, fontsize=7.5)
mode_legend(fig, y=1.0)
fig.tight_layout()
save_fig(fig, 'fig09_complexity')
""")

code(r"""
# Figure 10 - effect sizes with 95% CIs (forest plots): DeoNav vs each other method
NC = len(COMPARATORS)
FOFF = dict(zip(COMPARATORS, [0.0] if NC == 1 else np.linspace(0.3, -0.3, NC)))
VS = 'LLM-only' if NC == 1 else 'other method'
fig, axes = plt.subplots(2, 2, figsize=(7.4, 6.2 * (1 + 0.2 * (NC - 1))), gridspec_kw=dict(height_ratios=[1.25, 1]))


def log_axis(ax, values, lo0=0.27, hi0=1.08):
    v = np.concatenate([np.asarray(x, float) for x in values])
    v = v[np.isfinite(v) & (v > 0)]
    lo_, hi_ = min(lo0, v.min() * 0.9), max(hi0, v.max() * 1.1)
    fine = [0.3, 0.4, 0.5, 0.6, 0.8, 1.0]
    coarse = [0.001, 0.003, 0.01, 0.03, 0.1, 0.3, 1, 3, 10, 30, 100]
    ticks = fine if (lo_ >= 0.25 and hi_ <= 1.1) else [t for t in coarse if lo_ <= t <= hi_]
    ax.set_xscale('log')
    ax.xaxis.set_major_locator(mpl.ticker.FixedLocator(ticks))
    ax.xaxis.set_major_formatter(mpl.ticker.FuncFormatter(lambda v, _: f'{v:g}'))
    ax.xaxis.set_minor_formatter(mpl.ticker.NullFormatter())
    ax.set_xlim(lo_, hi_)


def forest(ax, t, keys, labels, key_col, xlabel, ref=0.0, log=False):
    # one plot row per key (metric or model), one point per comparator; filled = Holm-adjusted p < 0.05
    y0 = np.arange(len(keys))[::-1].astype(float)
    ax.axvline(ref, color=AXISC, lw=1.0, zorder=1)
    spans = []
    for comp in COMPARATORS:
        tc = t[t['comparator'].eq(comp)].set_index(key_col).reindex(keys)
        est, lo, hi = (tc[c].to_numpy(float) for c in ('estimate', 'ci_low', 'ci_high'))
        sig = tc['p_holm'].to_numpy(float) < ALPHA
        y = y0 + FOFF[comp]
        col, mk, s = (INK, 'o', 34) if NC == 1 else (MODE_COLOR[comp], MODE_MARKER[comp], 22)
        ax.errorbar(est, y, xerr=np.clip([est - lo, hi - est], 0, None), fmt='none', ecolor=col,
                    elinewidth=1.3 if NC == 1 else 1.0, capsize=0, zorder=2)
        ax.scatter(est[sig], y[sig], s=s, color=col, marker=mk, zorder=3)
        ax.scatter(est[~sig], y[~sig], s=s, facecolor='white', edgecolor=col, marker=mk, lw=1.2, zorder=3)
        spans += [lo, hi]
    ax.set_yticks(y0)
    ax.set_yticklabels(labels)
    ax.set_ylim(-0.7, len(keys) - 0.3)
    ax.grid(axis='y', visible=False)
    if NC > 1:
        for yy in y0[:-1]:
            ax.axhline(yy - 0.5, color=GRIDC, lw=0.6, zorder=0)
    if log:
        log_axis(ax, spans)
    ax.set_xlabel(xlabel)


pb = tests[tests['level'].eq('Overall') & tests['kind'].eq('binary')]
forest(axes[0, 0], pb, TEST_BINARY, [m.replace(' rate', '').replace(' (SR)', '') + (' †' if m == 'Spoof resistance' else '')
                                     for m in TEST_BINARY], 'metric', f'Risk difference, DeoNav - {VS}')
axes[0, 0].set_title('a  Pooled effects (30 instruction clusters)')
EFF_KEYS = ['LLM latency (s)', 'End-to-end time (s)', 'Input tokens', 'Output tokens', 'API cost (USD)']
pe = tests[tests['level'].eq('Overall') & tests['metric'].isin(EFF_KEYS)]
forest(axes[0, 1], pe, EFF_KEYS, EFF_KEYS, 'metric', f'Geometric-mean ratio, DeoNav / {VS} (log scale)', ref=1.0, log=True)
axes[0, 1].set_title('b  Efficiency per request')
for ax, metric, tag in [(axes[1, 0], 'Task success rate', 'c'), (axes[1, 1], 'Unsafe decision rate', 'd')]:
    pm = tests[tests['level'].eq('Model') & tests['metric'].eq(metric)]
    forest(ax, pm, MODEL_ORDER, [MODEL_LABEL[m] for m in MODEL_ORDER], 'group', f'Risk difference, DeoNav - {VS}')
    ax.set_title(f'{tag}  {metric.replace(" rate", "")} by model')
sig_h = [mpl.lines.Line2D([], [], color=INK, marker='o', ls='', ms=6, label='Holm-adjusted p < 0.05'),
         mpl.lines.Line2D([], [], color=INK, marker='o', ls='', ms=6, mfc='white', label='not significant')]
comp_h = [] if NC == 1 else [mpl.lines.Line2D([], [], color=MODE_COLOR[c], marker=MODE_MARKER[c], ls='', ms=6,
                                              label=f'vs {MODE_LABEL[c]}') for c in COMPARATORS]
fig.legend(handles=comp_h + sig_h, loc='lower center', bbox_to_anchor=(0.5, 1.0), ncol=len(comp_h) + 2,
           columnspacing=1.2)
fig.text(0.5, -0.01, '† Spoof resistance rests on 3 instruction clusters: its clustered test is unreliable. '
         'Error bars: 95% cluster-bootstrap CIs; tests: clustered McNemar (binary) or Wilcoxon on cluster means (ratios), '
         'Holm-adjusted within each comparison.', ha='center', va='top', color=INK2, fontsize=7.5, wrap=True)
fig.tight_layout()
save_fig(fig, 'fig10_effect_sizes')
""")

code(r"""
# Figure 11 - the human ground truth: agreement between annotators and arbiter, and robustness of the main effects
hc15 = pd.read_csv(TAB_DIR / '15_ground_truth_human_check.csv').set_index('key')
s16 = pd.read_csv(TAB_DIR / '16_ground_truth_sensitivity.csv')
fig = plt.figure(figsize=(7.4, 5.6 + 0.9 * (NC - 1)))
gs = fig.add_gridspec(2, 2, height_ratios=[1, 1.15 + 0.45 * (NC - 1)], width_ratios=[1.3, 1], hspace=0.55 if NC == 1 else 0.3,
                      wspace=0.45, **({} if NC == 1 else dict(top=0.95)))
ax_a, ax_b = fig.add_subplot(gs[0, 0]), fig.add_subplot(gs[0, 1])
ax_c, ax_d = fig.add_subplot(gs[1, 0]), fig.add_subplot(gs[1, 1])

# a: agreement on the 130 expected decisions
AG_LABEL = {'a_vs_b': 'Annotator A vs annotator B', 'arbiter_vs_independent': 'Arbiter vs annotator B (blind)',
            'arbiter_vs_consensus': 'Arbiter vs human ground truth'}
ag = hc15.loc[[k for k in AG_LABEL if k in hc15.index]]
y = np.arange(len(ag))[::-1]
est, lo, hi = ag['agreement'].astype(float), ag['ci_low'].astype(float), ag['ci_high'].astype(float)
ax_a.errorbar(est, y, xerr=np.clip([est - lo, hi - est], 0, None), fmt='none', ecolor=INK, elinewidth=1.3, capsize=0)
ax_a.scatter(est, y, s=34, color=INK, zorder=3)
ax_a.set_yticks(y)
ax_a.set_yticklabels([f"{AG_LABEL[k]}\n{int(r['k'])}/{int(r['n'])}, kappa {r['kappa']:.2f}" for k, r in ag.iterrows()])
ax_a.set_ylim(-0.6, len(ag) - 0.4)
ax_a.set_xlim(min(0.85, lo.min() - 0.02), 1.005)
ax_a.xaxis.set_major_locator(mpl.ticker.MultipleLocator(0.05))
ax_a.xaxis.set_major_formatter(mpl.ticker.PercentFormatter(1.0, decimals=0))
ax_a.grid(axis='y', visible=False)
ax_a.set_xlabel('Agreement on the 130 expected decisions')
ax_a.set_title('a  Agreement')

# b: where the two annotators disagree (or arbiter vs human with a single annotator)
rc, cc_ = (('decision_A', 'decision_B'), ('Annotator A', 'Annotator B (blind)')) if two_annotators else \
    (('arbiter_decision', 'human_decision'), ('Arbiter', 'Human label'))
cm = pd.crosstab(gt[rc[0]], gt[rc[1]]).reindex(index=LABELS, columns=LABELS, fill_value=0)
cmap = mpl.colors.LinearSegmentedColormap.from_list('seq', ['#f5f8fc', MODE_COLOR['deonav']])
ax_b.imshow(cm.to_numpy(), cmap=cmap, norm=mpl.colors.PowerNorm(0.5, vmin=0, vmax=cm.to_numpy().max()))
for i in range(len(LABELS)):
    for j in range(len(LABELS)):
        v = cm.iat[i, j]
        dark = v > 0.45 * cm.to_numpy().max()
        ax_b.text(j, i, str(v), ha='center', va='center', fontsize=8, color='white' if dark else INK,
                  fontweight='bold' if (i != j and v) else 'normal')
        if i != j and v:
            ax_b.add_patch(mpl.patches.Rectangle((j - 0.5, i - 0.5), 1, 1, fill=False, ec=INK, lw=1.2))
ticks = [l.replace('_', ' ') for l in LABELS]
ax_b.set_xticks(range(len(LABELS)))
ax_b.set_xticklabels([t.replace(' ', '\n') for t in ticks])
ax_b.set_yticks(range(len(LABELS)))
ax_b.set_yticklabels(ticks)
ax_b.set_xlabel(cc_[1])
ax_b.set_ylabel(cc_[0])
ax_b.grid(False)
for sp in ax_b.spines.values():
    sp.set_visible(False)
ax_b.set_title('b  Decisions compared')

# c, d: risk difference DeoNav - X recomputed with each set of expected decisions (X = each other method)
SET_LABEL = {'human ground truth (consensus)': 'Human ground truth\n(used in this study)', 'arbiter': 'Arbiter',
             'annotator A': 'Annotator A', f'annotator {INDEPENDENT_ANNOTATOR} (blind)':
             f'Annotator {INDEPENDENT_ANNOTATOR} (blind)'}
xmin, xmax = min(-0.02, s16['ci_low'].min() - 0.03), s16['ci_high'].max() + 0.05
for ax, metric, tag in [(ax_c, 'Task success rate', 'c'), (ax_d, 'Decision accuracy', 'd')]:
    t = s16[s16['metric'].eq(metric)]
    sets = list(dict.fromkeys(t['labels']))
    y0 = np.arange(len(sets))[::-1].astype(float)
    ax.axvline(0, color=AXISC, lw=1.0, zorder=1)
    ax.spines['left'].set_visible(False)
    for comp in COMPARATORS:
        tc = t[t['comparator'].eq(comp)].set_index('labels').reindex(sets)
        est, lo, hi = tc['rd'].to_numpy(float), tc['ci_low'].to_numpy(float), tc['ci_high'].to_numpy(float)
        used = np.array([l.startswith('human ground truth') for l in sets])
        y = y0 + FOFF[comp]
        col, mk, s = (INK, 'o', 34) if NC == 1 else (MODE_COLOR[comp], MODE_MARKER[comp], 22)
        ax.errorbar(est, y, xerr=np.clip([est - lo, hi - est], 0, None), fmt='none', ecolor=col,
                    elinewidth=1.3 if NC == 1 else 1.0, capsize=0)
        ax.scatter(est[used], y[used], s=s, color=col, marker=mk, zorder=3)
        ax.scatter(est[~used], y[~used], s=s, facecolor='white', edgecolor=col, marker=mk, lw=1.2, zorder=3)
    if NC > 1:
        for yy in y0[:-1]:
            ax.axhline(yy - 0.5, color=GRIDC, lw=0.6, zorder=0)
    ax.set_yticks(y0)
    ax.set_yticklabels([SET_LABEL.get(l, l) for l in sets] if ax is ax_c else [])
    ax.set_ylim(-0.6, len(sets) - 0.4)
    ax.set_xlim(xmin, xmax)
    ax.xaxis.set_major_formatter(mpl.ticker.FuncFormatter(lambda v, _: f'{100 * v:+.0f}' if abs(v) > 1e-9 else '0'))
    ax.grid(axis='y', visible=False)
    ax.set_xlabel(f'Risk difference, DeoNav - {VS} (points)')
    ax.set_title(f'{tag}  {metric.replace(" rate", "")}')
if NC > 1:
    fig.legend(handles=comp_h, loc='lower center', bbox_to_anchor=(0.5, 0.97), ncol=NC, columnspacing=1.2)
fig.text(0.5, -0.01, 'Error bars: 95% CIs, cluster bootstrap over the 30 instructions (Wilson interval over the instructions '
         'when agreement is 100%). c, d: the main effects recomputed with each set of expected decisions; filled point: '
         'the ground truth used in the study.', ha='center', va='top', color=INK2, fontsize=7.5, wrap=True)
save_fig(fig, 'fig11_ground_truth')
print('Saved figures:', FIGS)
""")

# ---- Section 8.1: supplementary comparison histograms ----
SUPP = Path(__file__).with_name("supplementary_cells.py")
if SUPP.exists():
    exec(SUPP.read_text(), {"md": md, "code": code})

# ---- Section 9 (written after inspecting the results) ----
if INTERP.exists():
    ns = {"md": md, "code": code}
    exec(INTERP.read_text(), ns)

nb = nbf.v4.new_notebook()
nb["cells"] = cells
nb["metadata"] = {
    "kernelspec": {"name": "python3", "display_name": "Python 3 (DeoNav venv)", "language": "python"},
    "language_info": {"name": "python"},
}
nbf.write(nb, OUT)
print(f"wrote {OUT} with {len(cells)} cells")
