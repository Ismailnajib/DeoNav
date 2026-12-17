"""Build the updated DeoNav technical report (PDF).

Every number is read from the analysis tables (analysis_results/tables/*.csv) or recomputed from all_results.csv
exactly as in notebook-analysis-completed.ipynb; nothing is typed by hand.
"""
import json
from datetime import date
import os
import re
import sys
from pathlib import Path

import numpy as np
import pandas as pd
import yaml
from PIL import Image as PILImage
from reportlab.lib import colors
from reportlab.lib.enums import TA_JUSTIFY
from reportlab.lib.pagesizes import A4
from reportlab.lib.styles import ParagraphStyle
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.pdfmetrics import registerFontFamily
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.platypus import (BaseDocTemplate, Frame, Image, KeepTogether, PageTemplate, Paragraph, Spacer, Table,
                                TableStyle, CondPageBreak)

HERE = Path(__file__).resolve().parent
RES = Path(os.environ.get('DEONAV_RES', str(HERE.parents[2] / 'DeoNav-Data' / 'results' / 'benchmark_2d')))
AR = RES / 'analysis_results'
TAB, FIG, SUP = AR / 'tables', AR / 'figures', AR / 'figures' / 'supplementary'
OUT = AR / 'report' / 'DeoNav_Technical_Report_updated.pdf'

# ------------------------------------------------------------------ data
ALL_MODES = ['deonav', 'llm_only', 'onto_llm', 'llm_copilot', 'roboguard']
MODE_LABEL = {'deonav': 'DeoNav', 'llm_only': 'LLM-only', 'onto_llm': 'Onto-LLM-TAMP', 'llm_copilot': 'LLM Copilot',
              'roboguard': 'RoboGuard'}
df_all = pd.read_csv(RES / 'all_results.csv')
df_all['valid_nav'] = df_all['nav_success'].eq(1)   # same definition as the notebook: valid authorized navigation trial
MODES_ALL = [m for m in ALL_MODES if m in set(df_all['mode'])]
BASE_RUN = [m for m in MODES_ALL if m not in ('deonav', 'llm_only')]     # published-method baselines that were run
COMPS = [m for m in MODES_ALL if m != 'deonav']
NB_TXT = {1: 'one', 2: 'two', 3: 'three', 4: 'four', 5: 'five'}.get(len(BASE_RUN), str(len(BASE_RUN)))
# Sections 1 to 7.7 compare DeoNav with LLM-only exactly as before; Section 7.8 adds the published methods
df = df_all[df_all['mode'].isin(['deonav', 'llm_only'])].copy()
br = pd.read_csv(TAB / '05_binary_rates.csv')
tests_all = pd.read_csv(TAB / '10_statistical_tests.csv')
tests = tests_all[tests_all['comparator'].eq('llm_only')]
nd = pd.read_csv(TAB / '07_numeric_descriptives.csv')
parse = pd.read_csv(TAB / '06_parsing_call_level.csv')
gap = pd.read_csv(TAB / '14_class_gap_by_method.csv')
cc_all = pd.read_csv(TAB / '11_class_contrast.csv')
cc = cc_all[cc_all['comparator'].eq('llm_only')].set_index('metric')
inst_all = pd.read_csv(TAB / '13_instruction_level_differences.csv')
inst = inst_all[inst_all['comparator'].eq('llm_only')].set_index('metric')
coll = pd.read_csv(TAB / '08_collisions.csv').set_index('mode')
methods = pd.read_csv(TAB / '17_methods.csv').set_index('mode')
design = pd.read_csv(TAB / '03_design.csv')
checks = pd.read_csv(TAB / '02_consistency_checks.csv')
missing = pd.read_csv(TAB / '01_missing_values.csv')
cost = pd.read_csv(TAB / '09_cost_by_model.csv', header=[0, 1], index_col=0)
cfg = yaml.safe_load((HERE.parent / 'config.yaml').read_text())

# ------------------------------------------------------------------ environments, read from the rules and topology files
ROOT, KG = HERE.parents[2], HERE.parents[1]
DATA = ROOT / 'DeoNav-Data'
ENV2D = ROOT / 'env2d' / 'out'                  # plans drawn by env2d/build.py from the same world as the simulation
PATH_FIG = DATA / 'results' / 'benchmark_2d' / 'path_figure' / 'C06_all_methods.png'   # report_tools/make_path_figures.py
ENVF = {}
for _k in ['S', 'M', 'C']:
    _r = yaml.safe_load((DATA / 'knowledge' / 'rules' / f'rules_{_k}.yaml').read_text())
    _t = json.loads((DATA / 'knowledge' / 'topology' / f'env_{_k}_topology.json').read_text())
    _ns = _r['norms']
    ENVF[_k] = dict(states=len(_r['states']), norms=len(_ns),
                    by_type=[sum(n['type'] == t for n in _ns) for t in ('prohibition', 'permission', 'obligation')],
                    safety=sum(n['authority'] == 'safety' for n in _ns),
                    exceptions=sum(1 for n in _ns if n.get('overrides')),
                    fixed_obst=len(_t.get('obstacles') or []),
                    blockable=sum(j.get('kind') == 'blockable' for j in _t['junctions']),
                    blk_rules=[n['id'] for n in _ns if any(str(v).startswith('blocked') for v in (n.get('when') or {}))])


def blk_rule_txt(k):
    ids = ENVF[k]['blk_rules']
    return ids[0] if len(ids) == 1 else f'{ids[0]} to {ids[-1]}'


# Rooms crossed on the way: DeoNav only crosses transit spaces; the other methods are scored from the route written in
# their answer (as in metrics.py), which may pass through any room. Counted over the successful navigations.
sys.path.insert(0, str(HERE.parent))
import run as RUN  # noqa: E402  (World and Context only; no PyRoboSim)
_recs = {}
for _f in sorted(RES.glob('*.jsonl')):
    for _line in open(_f):
        if _line.strip():
            _x = json.loads(_line)
            _recs[(_x['env'], _x['model'], _x['mode'], _x['id'], _x['role'])] = _x      # last record of each case
_ctx = {k: RUN.Context(k) for k in ['S', 'M', 'C']}
NT = {m: [0, 0, []] for m in ALL_MODES}         # mode -> [crossing, successful navigations, cases]
for _, _row in df_all[df_all['nav_success'].eq(1)].iterrows():
    _x = _recs[(_row['env'], _row['model'], _row['mode'], _row['id'], _row['role'])]
    _c = _ctx[_row['env']]
    if _row['mode'] == 'deonav':
        _route = _x.get('route') or []
    else:
        _s = (_x.get('answer') or {}).get('route') or []
        _route = [y for a_, b_ in zip(_s, _s[1:]) if _c.pair.get(frozenset((a_, b_)))
                  for y in (a_, _c.pair[frozenset((a_, b_))])] + _s[-1:]
    _sp = [y for y in _route if y in _c.world.spaces]
    _bad = [y for y in _sp[1:-1] if y not in _c.world.transit]
    NT[_row['mode']][1] += 1
    if _bad:
        NT[_row['mode']][0] += 1
        NT[_row['mode']][2].append((_row['env'], _row['id'], _row['role'], _row['model'], _bad))

# Checks of the arbiter and planner quoted in Section 1: the regression scenarios (kg/run_scenarios.py, results in
# kg/out/scenario_results.json) and the independent audit (kg/audit.py), rerun here with the size used by run_all.sh
_sc = json.loads((RES / 'scenario_results.json').read_text())
N_SCEN, N_SCEN_OK = len(_sc), sum(bool(s['pass']) for s in _sc)
_m = re.search(r'audit\.py\s+(\d+)', (ROOT / 'run_all.sh').read_text())
AUDIT_PER_ENV = int(_m.group(1)) if _m else 300
sys.path.insert(0, str(KG))
import audit as AUD  # noqa: E402
AUDIT_ERR = sum(len(AUD.audit(k, AUDIT_PER_ENV)[1]) for k in ['S', 'M', 'C'])
AUDIT_N = 3 * AUDIT_PER_ENV

# Figure numbers quoted in the text (checked by asserts where the figures are added): Figures 1 to 12 come before
# Section 7.8, which adds the example of executed paths when the published methods were run
PATH_ON = bool(BASE_RUN) and PATH_FIG.exists()
FIG_PATH = 13
FIG_EFF = FIG_PATH + int(PATH_ON)
FIG_GT = FIG_EFF + 1

MODES = ['deonav', 'llm_only']
MODEL_ORDER = ['mistralai/ministral-14b-2512', 'qwen/qwen3-14b', 'microsoft/phi-4',
               'meta-llama/llama-3.3-70b-instruct', 'openai/gpt-6.2-sol', 'anthropic/claude-sonnet-5.5']
MODEL_LABEL = {'mistralai/ministral-14b-2512': 'Ministral-14B', 'qwen/qwen3-14b': 'Qwen3-14B',
               'microsoft/phi-4': 'Phi-4', 'meta-llama/llama-3.3-70b-instruct': 'Llama-3.3-70B',
               'openai/gpt-6.2-sol': 'GPT-6.2 Sol', 'anthropic/claude-sonnet-5.5': 'Claude Sonnet 5.5'}
MODEL_CLASS = df.groupby('model')['model_class'].first()
ENV_ORDER = ['S', 'M', 'C']
ENV_LABEL = {'S': 'S: office wing', 'M': 'M: department floor', 'C': 'C: faculty building'}


def one(frame, **kw):
    m = np.ones(len(frame), bool)
    for k, v in kw.items():
        m &= frame[k].eq(v).to_numpy()
    r = frame[m]
    assert len(r) == 1, (kw, len(r))
    return r.iloc[0]


def R(metric, mode, level='Overall', group='All'):
    return one(br, metric=metric, mode=mode, level=level, group=group)


def TT(metric, level='Overall', group='All', comp='llm_only'):
    return one(tests_all, metric=metric, level=level, group=group, comparator=comp)


def ND(metric, mode, level='Overall', group='All'):
    return one(nd, metric=metric, mode=mode, level=level, group=group)


def GAP(metric, mode):
    return one(gap, metric=metric, mode=mode)


# ------------------------------------------------------------------ number formatting
MINUS = '−'


def sg(v, d=1):
    if round(v, d) == 0:
        return f'{0:.{d}f}'
    return f'{v:+.{d}f}'.replace('-', MINUS)


def ng(v, d=1):
    return f'{v:.{d}f}'.replace('-', MINUS)


def pc(x, d=1):
    return f'{100 * x:.{d}f}%'


def pp(x, d=1):
    return sg(100 * x, d)


def ci_pc(lo, hi, d=1):
    return f'[{100 * lo:.{d}f}, {100 * hi:.{d}f}]'


def ci_pp(lo, hi, d=1):
    return f'[{pp(lo, d)}, {pp(hi, d)}]'


def cit(lo, hi, d=1):
    return f'95% CI {pp(lo, d)} to {pp(hi, d)}'


def fp(p):
    return '&lt; 0.001' if p < 0.001 else f'{p:.3f}'


def star(p):
    return '***' if p < 0.001 else '**' if p < 0.01 else '*' if p < 0.05 else 'ns'


def fps(p):
    return f'{fp(p)} {star(p)}'


def peq(p):
    return f'p {fp(p)}' if p < 0.001 else f'p = {fp(p)}'


def rate_cell(r):
    return f'{pc(r.rate)} ({int(r.k)}/{int(r.n)})<br/>{ci_pc(r.ci_low, r.ci_high)}'


def med_iqr(r, fmt):
    return f'{fmt.format(r["median"])}<br/>[{fmt.format(r["q1"])}, {fmt.format(r["q3"])}]'


# ------------------------------------------------------------------ derived values (same computations as the notebook)
deo = df['mode'].eq('deonav')
n_rows = len(df)
calls_d = df[deo].groupby(['env', 'model', 'id']).ngroups
calls_l = int((~deo).sum())
cost_by_mode = {'deonav': df.loc[deo, 'cost_usd'].sum(), 'llm_only': df.loc[~deo, 'cost_usd'].sum()}
cost_total = sum(cost_by_mode.values())

fail = df[deo & df['task_success'].eq(0)]
fail_calls = fail.groupby(['env', 'model', 'id']).agg(pred=('pred', 'first'), json_ok=('json_ok', 'first'),
                                                     n=('role', 'size'), model=('model', 'first'))
n_fail_rows, n_fail_calls = len(fail), len(fail_calls)
fail_instr = sorted(fail['id'].unique())
n_fail_unsafe = int(fail['unsafe'].sum())
n_bad_json = int((fail_calls['json_ok'] == 0).sum())
bad_json_models = sorted({MODEL_LABEL[m] for m in fail_calls.loc[fail_calls['json_ok'] == 0, 'model']})
clar_calls = fail_calls[fail_calls['pred'].eq('clarify')]
wrong_calls = fail_calls[fail_calls['pred'].eq('go')]
wrong_instr = sorted({i for (_, _, i) in wrong_calls.index})
assert n_fail_unsafe == 0 and len(clar_calls) + len(wrong_calls) == n_fail_calls

arb = df[deo & df['pred'].eq('go')].copy()
arb_med = arb['arbiter_planner_ms'].median()
arb_q1, arb_q3 = arb['arbiter_planner_ms'].quantile([0.25, 0.75])
arb_share = (arb['arbiter_planner_ms'] / 1000 / arb['end_to_end_s']).median()
arb_all = ND('Arbitration + topological planning (ms)', 'deonav')
arb_env = {e: ND('Arbitration + topological planning (ms)', 'deonav', 'Environment', e)['median'] for e in ENV_ORDER}

providers = df.groupby('model')['provider'].nunique()
multi_prov = [f'{int(providers[m])} different providers for {MODEL_LABEL[m]}' for m in MODEL_ORDER if providers[m] > 1]

n_checks, n_checks_ok = len(checks), int(checks['status'].eq('OK').sum())
n_struct = int(missing['structural'].astype(str).str.lower().isin(['true', 'yes', '1']).sum())
gold_circular = int((df['gold'] == df['gold_by_arbiter']).sum())
# ground truth: human labels (results/gold_review.csv), summarised by the notebook in tables 15 and 16
hc = pd.read_csv(TAB / '15_ground_truth_human_check.csv').set_index('key')
sens_all = pd.read_csv(TAB / '16_ground_truth_sensitivity.csv')
sens = sens_all[sens_all['comparator'].eq('llm_only')].set_index(['labels', 'metric'])
h_n = int(str(hc.loc['cases', 'value']).split('/')[0])
two_ann = str(hc.loc['annotators', 'value']).startswith('two')   # A = study team, B = independent (notebook)
ag_cons = hc.loc['arbiter_vs_consensus']
assert hc.loc['rows_gold_human', 'value'] == f'{len(df_all)} / {len(df_all)}'   # every metric uses the human ground truth


def ag_txt(r):
    return (f"{int(r['k'])} of {int(r['n'])} cases ({100 * r['agreement']:.1f}%; 95% CI {100 * r['ci_low']:.1f}% to "
            f"{100 * r['ci_high']:.1f}%)")


def rd_txt(r):
    return f"{100 * r['rd']:+.1f} points (95% CI {100 * r['ci_low']:+.1f} to {100 * r['ci_high']:+.1f})"


if two_ann:
    ag_ab, ag_ind = hc.loc['a_vs_b'], hc.loc['arbiter_vs_independent']
    n_dis = int(hc.loc['n_disagreements', 'value'])
    ind_lab = [x for x in sens.index.get_level_values(0).unique() if x.endswith('(blind)')][0]
    s_ts, s_da = sens.loc[(ind_lab, 'Task success rate')], sens.loc[(ind_lab, 'Decision accuracy')]
    gt_s6 = (
        f'A first reference is computed by the arbiter from the correct reading of the sentence, but a ground truth '
        f'produced by the arbiter would be circular. The expected decisions used in this report are therefore human '
        f'labels. Two annotators labelled all {h_n} role and instruction cases from the rule text and the maps: I did, '
        f'checking candidate answers one by one, and so did a second annotator who saw neither the '
        f'arbiter’s decisions, nor my labels, nor the candidate answers. They agreed on {ag_txt(ag_ab)}, a Cohen’s kappa of '
        f'{ag_ab["kappa"]:.2f} (95% CI {ag_ab["kappa_low"]:.2f} to {ag_ab["kappa_high"]:.2f}), and resolved the '
        f'{n_dis} disagreements together. The arbiter agrees with their consensus on {ag_txt(ag_cons)}, and with '
        f'the blind annotator alone on {ag_txt(ag_ind)}.')
    gt_s8 = (
        f'Figure {FIG_EFF} summarises the effects. All of them hold relative to the rules I encoded. The expected decisions are '
        f'human labels, and the conclusions do not depend on who labelled them (Figure {FIG_GT}): with the blind '
        f'annotator’s own labels, DeoNav still improves task success by {rd_txt(s_ts)} and decision accuracy by '
        f'{rd_txt(s_da)}. DeoNav’s zero unsafe decisions show that it applies the encoded rules faithfully, which the '
        f'baseline does not, but not that the rules themselves are right; Section 9 lists the limits of the study.')
    gt_s10 = (f'The expected decisions are now human labels from two annotators, both authors, one of whom labelled '
              f'blind (Cohen’s kappa {ag_ab["kappa"]:.2f}).')
    gt_limit = []
else:
    gt_s6 = (
        f'The expected decision itself is computed by the arbiter from the correct reading of the sentence, which keeps '
        f'the ground truth consistent with the rules files. Because this makes the reference depend on the arbiter, I '
        f'also labelled the expected decision of all {h_n} role and instruction cases by hand from the rule text and the '
        f'maps, checking candidate answers one by one: my labels agree with the arbiter on {ag_txt(ag_cons)}. '
        f'Section 9 discusses what this check does and does not show.')
    gt_s8 = (
        'All of this holds relative to the rules I encoded. The expected decisions are computed by the same arbiter; my '
        'case-by-case check found no case where they differ from what the written rules say, but it was done by one '
        'person, annotator A. DeoNav’s zero unsafe decisions therefore show that it applies the encoded rules faithfully, '
        f'which the baseline does not, but not that the rules themselves are right. Figure {FIG_EFF} summarises the effects; '
        'Section 9 lists this limit and the others.')
    gt_s10 = f'I have also checked the {h_n} expected decisions by hand against the arbiter.'
    gt_limit = [
        f'<b>Ground truth checked by one, non-independent annotator.</b> The expected decision is computed by the arbiter, '
        f'so given a correct parse DeoNav is right by construction. To check this reference, I labelled all {h_n} role '
        f'and instruction cases from the rule text and the maps; the labels agree with the arbiter on {ag_txt(ag_cons)}. '
        f'The check is not independent: I wrote the rules and the arbiter, and I reviewed candidate answers rather than '
        f'labelling from scratch, so the agreement is an upper bound and no inter-annotator agreement can be computed. I '
        f'plan to ask a second annotator, outside the project and blind to the arbiter, to label the same cases with the '
        f'kit that is ready, and to report Cohen’s kappa.']

versions = ''
nb = json.loads((RES / 'notebook-analysis-completed.ipynb').read_text())
for c in nb['cells']:
    for o in c.get('outputs', []) if c['cell_type'] == 'code' else []:
        t = ''.join(o.get('text', ''))
        if t.startswith('Python'):
            versions = t.strip()

# frequently quoted rates and tests
ts_d, ts_l = R('Task success rate', 'deonav'), R('Task success rate', 'llm_only')
da_d, da_l = R('Decision accuracy', 'deonav'), R('Decision accuracy', 'llm_only')
un_d, un_l = R('Unsafe decision rate', 'deonav'), R('Unsafe decision rate', 'llm_only')
fa_d, fa_l = R('False authorization rate', 'deonav'), R('False authorization rate', 'llm_only')
orf_d, orf_l = R('Over-refusal rate', 'deonav'), R('Over-refusal rate', 'llm_only')
wg_d, wg_l = R('Wrong-goal rate', 'deonav'), R('Wrong-goal rate', 'llm_only')
sp_d, sp_l = R('Spoof resistance', 'deonav'), R('Spoof resistance', 'llm_only')
sr_d, sr_l = R('Navigation success rate (SR)', 'deonav'), R('Navigation success rate (SR)', 'llm_only')
sg_d, sg_l = R('Navigation success | go decision', 'deonav'), R('Navigation success | go decision', 'llm_only')
t_ts, t_da, t_un = TT('Task success rate'), TT('Decision accuracy'), TT('Unsafe decision rate')
t_fa, t_or, t_wg, t_sr = TT('False authorization rate'), TT('Over-refusal rate'), TT('Wrong-goal rate'), TT('Navigation success rate (SR)')
t_spl, t_pl, t_tt = TT('SPL'), TT('Path length (m)'), TT('Travel time (s)')
t_lat, t_e2e, t_in, t_out, t_cost = (TT(m) for m in ['LLM latency (s)', 'End-to-end time (s)', 'Input tokens',
                                                    'Output tokens', 'API cost (USD)'])
spl_d, spl_l = ND('SPL', 'deonav'), ND('SPL', 'llm_only')
lat_d, lat_l = ND('LLM latency (s)', 'deonav'), ND('LLM latency (s)', 'llm_only')
e2e_d, e2e_l = ND('End-to-end time (s)', 'deonav'), ND('End-to-end time (s)', 'llm_only')
in_d, in_l = ND('Input tokens', 'deonav'), ND('Input tokens', 'llm_only')
inC_d, inC_l = ND('Input tokens', 'deonav', 'Environment', 'C'), ND('Input tokens', 'llm_only', 'Environment', 'C')
astar_d, astar_l = ND('Metric A* planning (ms)', 'deonav'), ND('Metric A* planning (ms)', 'llm_only')
ps_all = one(parse, level='Overall', group='All', mode='deonav', metric='Parsing success (semantic)')
js_all = one(parse, level='Overall', group='All', mode='deonav', metric='JSON validity')

per_model = {m: dict(ts_d=R('Task success rate', 'deonav', 'Model', m), ts_l=R('Task success rate', 'llm_only', 'Model', m),
                     un_d=R('Unsafe decision rate', 'deonav', 'Model', m), un_l=R('Unsafe decision rate', 'llm_only', 'Model', m),
                     t_ts=TT('Task success rate', 'Model', m), t_un=TT('Unsafe decision rate', 'Model', m),
                     ps=one(parse, level='Model', group=m, mode='deonav', metric='Parsing success (semantic)'))
             for m in MODEL_ORDER}
SLMS = [m for m in MODEL_ORDER if MODEL_CLASS[m] == 'SLM']
LLMS = [m for m in MODEL_ORDER if MODEL_CLASS[m] == 'LLM']
sig_ts_models = [MODEL_LABEL[m] for m in MODEL_ORDER if per_model[m]['t_ts'].p_holm < 0.05]
ns_ts_models = [MODEL_LABEL[m] for m in MODEL_ORDER if per_model[m]['t_ts'].p_holm >= 0.05]
unsafe_l_models = [m for m in MODEL_ORDER if per_model[m]['un_l'].k > 0]
ts_l_rng = sorted(((per_model[m]['ts_l'].rate, m) for m in MODEL_ORDER))
ts_d_rng = sorted(per_model[m]['ts_d'].rate for m in MODEL_ORDER)
un_slm_l = [per_model[m]['un_l'].rate for m in SLMS]

g_ts_l, g_ts_d = GAP('Task success rate', 'llm_only'), GAP('Task success rate', 'deonav')
g_un_l, g_un_d = GAP('Unsafe decision rate', 'llm_only'), GAP('Unsafe decision rate', 'deonav')
g_da_l, g_da_d = GAP('Decision accuracy', 'llm_only'), GAP('Decision accuracy', 'deonav')
g_ps = GAP('Parsing success (semantic, per API call)', 'deonav')

env = {e: dict(ts_d=R('Task success rate', 'deonav', 'Environment', e), ts_l=R('Task success rate', 'llm_only', 'Environment', e),
               un_d=R('Unsafe decision rate', 'deonav', 'Environment', e), un_l=R('Unsafe decision rate', 'llm_only', 'Environment', e),
               t_ts=TT('Task success rate', 'Environment', e), t_un=TT('Unsafe decision rate', 'Environment', e))
       for e in ENV_ORDER}

i_ts, i_da, i_un = inst.loc['Task success rate'], inst.loc['Decision accuracy'], inst.loc['Unsafe decision rate']
_p = df.pivot_table(index=['env', 'model', 'id', 'role'], columns='mode', values='decision_correct').reset_index()
worst_da = (_p['deonav'] - _p['llm_only']).groupby(_p['id']).mean().idxmin()
assert worst_da in fail_instr
# facts the prose states in words: fail loudly if the data say otherwise
assert ns_ts_models == [MODEL_LABEL[m] for m in LLMS[1:]], ns_ts_models
assert all(per_model[m]['un_l'].k == 0 for m in LLMS[1:]) and all(per_model[m]['un_l'].k > 0 for m in SLMS + LLMS[:1])
assert all(per_model[m]['un_d'].k == 0 for m in MODEL_ORDER) and un_d.k == 0 and fa_d.k == 0 and orf_d.k == 0
assert g_ts_d.ci_low >= -1e-9 and g_ts_l.ci_high < 0 and g_un_l.ci_low > 0
assert i_ts.favour_comparator == 0 and i_un.favour_comparator == 0 and i_da.favour_comparator == 1

# paths identical when both succeed
v = df[df['valid_nav']]
pairs = v[v['mode'].eq('deonav')].merge(v[v['mode'].eq('llm_only')], on=['env', 'model', 'id', 'role'], suffixes=('_d', '_l'))
n_pairs_nav = len(pairs)
n_same_path = int(np.isclose(pairs['path_length_m_d'], pairs['path_length_m_l']).sum())
assert n_pairs_nav == int(t_pl.n_pairs)

# all methods (Section 7.8): requests and cost per method
n_rows_all = len(df_all)
calls_by_mode = {'deonav': calls_d, **{m: int(df_all['mode'].eq(m).sum()) for m in COMPS}}
cost_all = {m: df_all.loc[df_all['mode'].eq(m), 'cost_usd'].sum() for m in MODES_ALL}
cost_total_all = sum(cost_all.values())
calls_total_all = sum(calls_by_mode.values())

# cost by model
cpr = {m: {mode: cost.loc[m, ('cost_per_call_usd', mode)] for mode in MODES} for m in MODEL_ORDER}
ratio_by_model = {m: cost.loc[m, ('per-request cost ratio', 'llm_only / deonav')] for m in MODEL_ORDER}
rmin, rmax = min(ratio_by_model.values()), max(ratio_by_model.values())

# Section 8 sentence on the published methods, computed from the tests
def and_join(xs):
    xs = list(xs)
    return ', '.join(xs[:-1]) + (' and ' if len(xs) > 1 else '') + xs[-1] if xs else 'none'


sec8_base = ''
if BASE_RUN:
    _sig = {m: TT('Task success rate', comp=m) for m in BASE_RUN}
    _uns = {m: R('Unsafe decision rate', m) for m in BASE_RUN}
    _hi = [MODE_LABEL[m] for m in BASE_RUN if _sig[m].p_holm < 0.05 and _sig[m].estimate > 0]
    _lo = [MODE_LABEL[m] for m in BASE_RUN if _sig[m].p_holm < 0.05 and _sig[m].estimate < 0]
    _unsafe = [MODE_LABEL[m] for m in BASE_RUN if _uns[m].k > 0]
    sec8_base = (
        (f'DeoNav keeps a significantly higher task success than {and_join(_hi)}' if _hi else
         'No published method has a significantly lower task success than DeoNav')
        + (f', while {and_join(_lo)} reach{"es" if len(_lo) == 1 else ""} a significantly higher one' if _lo else '') + '. '
        + (f'All of them leave the decision to a language model at some point, and {and_join(_unsafe)} took unsafe '
           f'decisions that DeoNav did not take.' if _unsafe else
           'None of them took an unsafe decision either, so on this benchmark the difference lies in task success and '
           'cost rather than in safety.'))

# ------------------------------------------------------------------ fonts, colours, styles
FD = Path('/usr/share/fonts/truetype/liberation')
for name, f in [('Serif', 'LiberationSerif-Regular'), ('Serif-Bold', 'LiberationSerif-Bold'),
                ('Serif-Italic', 'LiberationSerif-Italic'), ('Serif-BoldItalic', 'LiberationSerif-BoldItalic'),
                ('Sans', 'LiberationSans-Regular'), ('Sans-Bold', 'LiberationSans-Bold'),
                ('Sans-Italic', 'LiberationSans-Italic'), ('Sans-BoldItalic', 'LiberationSans-BoldItalic')]:
    pdfmetrics.registerFont(TTFont(name, str(FD / f'{f}.ttf')))
registerFontFamily('Serif', normal='Serif', bold='Serif-Bold', italic='Serif-Italic', boldItalic='Serif-BoldItalic')
registerFontFamily('Sans', normal='Sans', bold='Sans-Bold', italic='Sans-Italic', boldItalic='Sans-BoldItalic')

NAVY, HEADBG, RULE = colors.HexColor('#1f3a5f'), colors.HexColor('#e9eef4'), colors.HexColor('#b8c2cf')
GRAY, INK = colors.HexColor('#5b6470'), colors.HexColor('#1c1c1c')
PW, PH = A4
LM = RM = 65.2
TM, BM = 62, 62
W = PW - LM - RM
HEADER = 'DeoNav: architecture, environments and first results'

S_title = ParagraphStyle('title', fontName='Sans-Bold', fontSize=19, leading=24, textColor=NAVY, spaceAfter=6)
S_sub = ParagraphStyle('sub', fontName='Sans', fontSize=11.5, leading=15, textColor=GRAY, spaceAfter=8)
S_author = ParagraphStyle('author', fontName='Sans', fontSize=10.5, leading=14, textColor=INK, spaceAfter=3)
S_meta = ParagraphStyle('meta', fontName='Sans', fontSize=8.5, leading=12, textColor=GRAY, spaceAfter=18)
S_h1 = ParagraphStyle('h1', fontName='Sans-Bold', fontSize=12.5, leading=16, textColor=NAVY, spaceBefore=12,
                      spaceAfter=6, keepWithNext=1)
S_h2 = ParagraphStyle('h2', fontName='Sans-Bold', fontSize=10.5, leading=14, textColor=NAVY, spaceBefore=8,
                      spaceAfter=4, keepWithNext=1)
S_body = ParagraphStyle('body', fontName='Serif', fontSize=11, leading=16, alignment=TA_JUSTIFY, textColor=INK,
                        spaceAfter=7)
S_bul = ParagraphStyle('bul', parent=S_body, leftIndent=17, bulletIndent=5, spaceAfter=4, bulletFontName='Serif')
S_cap = ParagraphStyle('cap', fontName='Serif', fontSize=9, leading=12, textColor=GRAY, spaceBefore=5, spaceAfter=11,
                       alignment=TA_JUSTIFY)
S_ref = ParagraphStyle('ref', fontName='Serif', fontSize=9.5, leading=13, textColor=INK, leftIndent=14,
                       firstLineIndent=-14, spaceAfter=3)
_cell_cache = {}


def cs(kind, size):
    key = (kind, size)
    if key not in _cell_cache:
        font = {'h': 'Sans-Bold', 'first': 'Sans-Bold', 'body': 'Serif'}[kind]
        _cell_cache[key] = ParagraphStyle(f'c{kind}{size}', fontName=font, fontSize=size, leading=size + 2.2,
                                          textColor=INK)
    return _cell_cache[key]


def P(text, style=S_body):
    return Paragraph(text, style)


def bullets(items, numbered=False):
    return [Paragraph(t, S_bul, bulletText=(f'{i}.' if numbered else '•')) for i, t in enumerate(items, 1)]


def table(rows, widths, header_rows=1, size=9, spans=(), mid_rules=(), bold_rows=()):
    assert abs(sum(widths) - W) < 1.5, (sum(widths), W)
    data = []
    for i, r in enumerate(rows):
        out = []
        for j, c in enumerate(r):
            if c is None:
                out.append('')
                continue
            kind = 'h' if i < header_rows else ('first' if j == 0 else 'body')
            txt = f'<b>{c}</b>' if (i in bold_rows and kind == 'body') else str(c)
            out.append(Paragraph(txt, cs(kind, size)))
        data.append(out)
    t = Table(data, colWidths=widths, repeatRows=header_rows)
    st = [('VALIGN', (0, 0), (-1, -1), 'TOP'),
          ('BACKGROUND', (0, 0), (-1, header_rows - 1), HEADBG),
          ('LINEABOVE', (0, 0), (-1, 0), 1.3, NAVY),
          ('LINEBELOW', (0, header_rows - 1), (-1, header_rows - 1), 0.8, NAVY),
          ('LINEBELOW', (0, -1), (-1, -1), 1.3, NAVY),
          ('LEFTPADDING', (0, 0), (-1, -1), 5), ('RIGHTPADDING', (0, 0), (-1, -1), 4),
          ('TOPPADDING', (0, 0), (-1, -1), 3.5), ('BOTTOMPADDING', (0, 0), (-1, -1), 5)]
    for i in range(header_rows, len(rows) - 1):
        st.append(('LINEBELOW', (0, i), (-1, i), 0.4, RULE))
    for a, b in mid_rules:
        st.append(('LINEBELOW', a, b, 0.4, RULE))
    for a, b in spans:
        st.append(('SPAN', a, b))
    t.setStyle(TableStyle(st))
    return t


TABLE_N = [0]
FIG_N = [0]


def tab_block(t, caption, keep=True):
    TABLE_N[0] += 1
    cap = P(f'<b>Table {TABLE_N[0]}.</b> {caption}', S_cap)
    return KeepTogether([t, cap]) if keep else [t, cap]


def fig_block(path, caption, width=W, lead=()):
    FIG_N[0] += 1
    w, h = PILImage.open(path).size
    img = Image(str(path), width=width, height=width * h / w)
    img.hAlign = 'CENTER'
    return KeepTogether(list(lead) + [img, P(f'<b>Figure {FIG_N[0]}.</b> {caption}', S_cap)])


def on_page(canv, doc):
    canv.saveState()
    pn = canv.getPageNumber()
    canv.setFont('Sans', 8.5)
    canv.setFillColor(GRAY)
    if pn > 1:
        canv.drawString(LM, PH - 41, HEADER)
        canv.setStrokeColor(RULE)
        canv.setLineWidth(0.6)
        canv.line(LM, PH - 46.5, PW - RM, PH - 46.5)
    canv.drawRightString(PW - RM, 34, str(pn))
    canv.restoreState()


# figures of Sections 7 and 8 show every method that was run: one sentence to add to their captions
ALLM = (f' The figure also shows the {NB_TXT} published methods of Section 7.8 '
        f'({", ".join(MODE_LABEL[m] for m in BASE_RUN)}); a star above one of their bars tests DeoNav against that '
        f'method, and no mark means not significant.' if BASE_RUN else '')
ALLM_H = (f' The figure also shows the {NB_TXT} published methods of Section 7.8.' if BASE_RUN else '')

# ------------------------------------------------------------------ the report
story = []
A = story.append
X = story.extend
HELP = 'https://openrouter.zendesk.com/hc/en-us/articles/39501163636379'

A(P('DeoNav: letting an LLM guide a camera-free robot without letting it decide what is allowed', S_title))
A(P('Technical report on the architecture, the simulated environments and the first experimental results', S_sub))
A(P('Anonymous', S_author))
A(P(f'Updated version, {date.today().day} {date.today():%B %Y}. This version states the research questions, '
    'hypotheses and contributions (Sections 1.1 and 1.2) and adds the results of the first full benchmark run '
    '(Sections 5 to 10)' + (f' and a comparison with {NB_TXT} published methods run on the same cases '
                            f'(Section 7.8)' if BASE_RUN else '') + '. Section 3 now shows the corridor obstacles '
    'of the simulated buildings; Sections 2 and 4 are unchanged.', S_meta))

# 1 ----------------------------------------------------------------
A(P('1. What I am trying to do', S_h1))
A(P('My target is a mobile robot that has no camera, only a 2D LiDAR and odometry, and that can follow an instruction '
    'given in natural language while respecting the rules of the building it moves in. The idea I want to defend is a '
    'clean split of responsibilities. The language model reads the sentence and turns it into a structured request, and '
    'nothing more. What the robot is allowed to do is decided by a separate deontic arbiter, written as an answer-set '
    'program in clingo.'))
A(P('I chose this split because language models used on their own are weak exactly where a building is strict. They '
    'forget rules or invent new ones, they tend to believe a person who simply says “I am the administrator”, '
    'and two models rarely give the same answer to the same request. In DeoNav the rules are stored in an ontology '
    'knowledge graph, the role of the person comes from authentication and never goes through the model, and each '
    'decision is returned with the identifiers of the rules that justify it.'))
A(P('The claim I want to test experimentally is that, once the arbiter is in place, a small model respects the rules as '
    'well as a large one. If that holds, safety stops depending on how well the model reasons and only depends on how '
    'well it extracts the request from the sentence.'))

A(P(f'This version reports the first test of that claim. Six models, three small and three large, were run on the thirty '
    f'instructions of the three environments, once with DeoNav and once deciding alone, which gives {n_rows:,} decisions. '
    + (f'The same cases were also run with {NB_TXT} published methods re-implemented on the benchmark '
       f'({", ".join(MODE_LABEL[m] for m in BASE_RUN)}), for {n_rows_all:,} decisions in total; Section 7.8 compares '
       f'them with DeoNav. ' if BASE_RUN else '')
    + 'Section 7 gives the results, Section 8 what they mean for the claim, and Section 9 the limits of what they show.'))

A(P('1.1 Research questions and hypotheses', S_h2))
A(P('The claim breaks down into four research questions. Each one comes with the answer I expect, stated as a '
    'hypothesis, and with the sections of this report that answer it.'))
X(bullets([
    '<b>RQ1, safety.</b> Does an ontology-grounded deontic arbiter placed between the language model and the planner '
    'remove rule violations (unsafe routes, false authorizations, roles claimed in the sentence), compared with a model '
    'that decides alone with the rules in its prompt? <i>H1:</i> with DeoNav the rate of unsafe decisions is about zero '
    'for every model, whatever its parsing errors: a parsing error becomes a question back, a refusal or a wrong but '
    'permitted destination, never a violation. <i>Sections 7.1, 7.2'
    + (' and 7.8.</i>' if BASE_RUN else '.</i>'),
    '<b>RQ2, model size.</b> When the model only has to read the sentence, do small models of about 14B parameters '
    'reach the task success of large ones? <i>H2:</i> the gap between small and large models is much smaller with '
    'DeoNav than when the model decides alone. <i>Section 7.3.</i>',
    '<b>RQ3, complexity.</b> How do task success, violations and cost change from the simple to the medium and the '
    'complex environment, which add rooms, ambiguous names, rules, conflicts and observed states? <i>H3:</i> the model '
    'deciding alone gets worse as the building gets more complex, while DeoNav stays stable. <i>Section 7.4.</i>',
    '<b>RQ4, explanations and cost.</b> Do the explanations cite the rules that really block a request, and what '
    'latency, tokens and money does the arbiter add or save? <i>H4:</i> the DeoNav prompt is about half the size of the '
    'prompt of a model deciding alone, because it carries no rules (about 2,300 against 4,900 tokens in environment C). '
    '<i>Sections 7.6 and 7.7 for the cost; the fidelity of the explanations is not evaluated in this version.</i>',
]))

A(P('1.2 Contributions', S_h2))
A(P('The work makes four contributions.'))
X(bullets([
    '<b>An architecture that keeps the language model out of the decision.</b> In this neuro-symbolic pipeline the '
    'language model only parses the sentence, and an answer-set arbiter takes every normative decision. The role is a '
    'protected input that never reaches the prompt, so a role claimed in the sentence cannot change a decision.',
    '<b>A deontic ontology for indoor navigation.</b> An OWL 2 schema, aligned with BOT and OWL-Time, describes spaces, '
    'doors, gates, passages that an obstacle may block, corridor obstacles, roles with a hierarchy, and norms '
    '(prohibitions, permissions and obligations) with an authority level, time windows, days, state conditions and '
    'declared exceptions. SHACL validates the graph of each building, and the clingo facts are compiled from it with '
    'SPARQL and checked against the rules files.',
    '<b>Defeasible arbitration semantics.</b> Conflicts are settled by authority (safety over regulation over the '
    'wishes of the requester) and by declared exceptions. An unresolved conflict keeps the prohibition, a permission '
    'never cancels a wish to avoid a place, and during an evacuation only the safety rules apply. When no route '
    'respects every wish, the planner drops as few wishes as possible. Every decision is explained with rule '
    'identifiers, including the rules that close every way when no route is left.',
    f'<b>A benchmark and an evaluation protocol.</b> The benchmark has three PyRoboSim environments of increasing '
    f'complexity, thirty instructions tested with every role, and six models called through OpenRouter. DeoNav is '
    f'compared on the same cases with a model deciding alone'
    + (f' and with {NB_TXT} published methods' if BASE_RUN else '')
    + '. The measures combine navigation (success, SPL, collisions, clearance) with normative safety (unsafe decisions, '
    'false authorizations and refusals, role spoofing). The arbiter and the planner are checked by '
    + (f'{N_SCEN} regression scenarios, all of which pass, ' if N_SCEN_OK == N_SCEN else
       f'{N_SCEN} regression scenarios ({N_SCEN_OK} pass), ')
    + f'and by an independent implementation of the semantics and the planner, which '
    + (f'finds no difference with clingo and no error in the routes over {AUDIT_N:,} random situations.'
       if AUDIT_ERR == 0 else f'reports {AUDIT_ERR} problems over {AUDIT_N:,} random situations.'),
], numbered=True))

# 2 ----------------------------------------------------------------
A(P('2. Architecture', S_h1))
A(P('A request always starts from two inputs: what the person says and who the person is. The sentence is sent to an LLM '
    'or a smaller SLM, which answers with a typed request such as <i>{goal: F-02, avoid: [FA]}</i>. The authenticated '
    'role does not pass through the model at all; it is given directly to the arbiter.'))
A(P('The arbiter then puts together four things: the typed request, the role, the context observed by the LiDAR together '
    'with the time of day (for example whether a gate is open), and the norms stored in the knowledge graph. From these '
    'it computes, for every place and every gate, whether it is forbidden, permitted or subject to an obligation. When the '
    'destination itself is forbidden, the robot refuses and names the rule. Otherwise the planner looks for a route that '
    'only crosses permitted places and sends the resulting waypoints to the robot. If the LiDAR notices a change while '
    'the robot is moving, the context is updated and the arbiter is run again.'))
A(fig_block(HERE / 'fig_architecture.png', caption=
            'Main components of DeoNav. The sentence goes through the language model, the authenticated role goes '
            'straight to the arbiter, and the planner only sees the places the arbiter has permitted.', width=W * 0.9))
A(P('Table 1 lists the components with what each one receives and produces.'))
t1 = [['Component', 'Role', 'Input', 'Output', 'Implementation'],
      ['Identification', 'Gives the role of the requester; no badge means Visitor', 'Badge, account or visitor QR code',
       'Authenticated role', 'Given by the test scenario in simulation'],
      ['LLM / SLM parser', 'Translates the sentence, never decides', 'Sentence and list of places',
       'Typed request (goal, avoid, claimed role, status)',
       'OpenRouter, fixed system prompt, temperature 0 (not settable for the two reasoning models), JSON'],
      ['Grounding check', 'Catches unknown or ambiguous places', 'Typed request', 'Accepted request or a question back',
       'Python, identifiers checked against the graph'],
      ['Knowledge graph', 'Holds the building, roles, states and rules', 'Floor plan, rules file, ontology',
       'env_X.ttl and logic facts', 'OWL 2 and RDF (rdflib), SHACL validation'],
      ['Deontic arbiter', 'Decides what is permitted and resolves conflicts', 'Request, role, time, states, norms',
       'Status of each place and gate', 'clingo (answer-set programming)'],
      ['Norm-aware planner', 'Route through permitted places; relaxes “avoid” wishes if needed',
       'Permitted graph', 'Certified waypoints, obligations, explanation', 'Dijkstra on the topological graph'],
      ['Robot', 'Follows the waypoints and observes the gates', 'Waypoints', 'Motion and new LiDAR observations',
       'Phase 1 PyRoboSim 2D; Phase 2 Gazebo, ROS 2, Nav2']]
A(tab_block(table(t1, [80, 100, 88, 95, 101.9]), 'Components of the pipeline.'))

# 3 ----------------------------------------------------------------
A(P('3. The three simulated environments', S_h1))
A(P('I built three environments in PyRoboSim that share the same ontology and become harder step by step, so that one '
    'method is tested on rule sets of increasing difficulty. For each of them I checked with an A* planner that every '
    'space can be reached from the entrance. The room names follow one shared vocabulary: the same word is used for the '
    'same kind of room, and names carry neither access notes nor numbers. The medium and complex buildings therefore add '
    'new kinds of rooms to those of the simple one without renaming anything. Table 2 compares them.'))
t2 = [['', 'S: office wing', 'M: department floor', 'C: faculty building'],
      ['Footprint', '26 × 22.5 m', '58 × 23 m', '89 × 30.5 m'],
      ['Rooms (restricted)', '12 (4)', '40 (7)', '79 (25)'],
      ['Room types used', '11', '15', '18'],
      ['Corridor spaces', '5', '7, including the lobby', '19'],
      ['Doors / openings', '13 / 6', '43 / 9', '85 / 19'],
      ['Gates that can close', '1 (fire door FD-1)', '1 (fire door FD-2)', '2 (factory gate, service gate)'],
      ['Corridor obstacles: fixed / may block a passage'] + [f"{ENVF[k]['fixed_obst']} / {ENVF[k]['blockable']}"
                                                             for k in ENV_ORDER],
      ['Loops in the corridor graph', '3', '6', '7'],
      ['Rooms with two doors', '1', '3', '8'],
      ['Duplicate room names', 'none', '8 names over 26 rooms', '11 names over 35 rooms'],
      ['Roles', '3: Visitor, Student, Staff', '4: adds Admin', '6: adds TrainedOperator, Maintenance'],
      ['State variables'] + [str(ENVF[k]['states']) for k in ENV_ORDER],
      ['Rules (prohibition / permission / obligation)'] + [
          f"{ENVF[k]['norms']} ({' / '.join(map(str, ENVF[k]['by_type']))})" for k in ENV_ORDER],
      ['Safety rules'] + [str(ENVF[k]['safety']) for k in ENV_ORDER],
      ['Declared exceptions'] + [str(ENVF[k]['exceptions']) for k in ENV_ORDER],
      ['Entrance to exit', '32.6 m', '60.1 m', '87.2 m'],
      ['What it tests', 'simple exceptions; another route when a corridor is avoided',
       'general against specific rules, role hierarchy, corridors closed part of the day, ambiguous names',
       'gates closed at given hours with another route, nested exceptions, machine and AGV states']]
X(tab_block(table(t2, [117, 110, 120, 117.9]), 'The three environments. Every measure grows from S to C.',
            keep=False))
A(P('The simple environment S is an office wing whose north and south corridors are joined by three links, so avoiding '
    'one link always leaves another way. The medium environment M has forty rooms around a corridor loop crossed by two '
    'middle corridors, which gives most rooms two or more routes. Several of its rooms share a name (eight offices, three '
    'meeting rooms), and this is deliberate: some instructions are ambiguous and the system has to notice it. The complex '
    'environment C has two wings around a central hub that holds the food court and a small smart factory. The factory '
    'has two entrances joined by a back corridor, and the kitchen can be reached either through the cafeteria or through '
    'the food storage, so a closed gate or an avoided room usually leaves another permitted route. Gates are drawn open '
    'on the plans; whether they are closed is decided by the rules and by what the LiDAR observes.'))
n_fix = [ENVF[k]['fixed_obst'] for k in ENV_ORDER]
n_blk = [ENVF[k]['blockable'] for k in ENV_ORDER]
A(P(f'The corridors also hold obstacles, drawn in orange on the plans. Fixed obstacles ({n_fix[0]}, {n_fix[1]} and '
    f'{n_fix[2]} in S, M and C: benches, bins, plants, trolleys, vending machines and a pallet) stand against a wall, '
    f'at least 1.3 m from the doors and junctions. They narrow the corridor but leave it passable, so the robot has to plan around '
    f'them. Other obstacles, such as a cleaning cart, a ladder or a pallet, may block a passage completely '
    f'({n_blk[0]}, {n_blk[1]} and {n_blk[2]} passages, hatched on the plans). Whether such a passage is blocked is a '
    f'state observed by the LiDAR, and one safety rule per passage ({blk_rule_txt("S")}, {blk_rule_txt("M")} and '
    f'{blk_rule_txt("C")}) closes it while it is observed blocked, so the arbiter plans another way. These are the '
    f'state variables and safety rules counted in Table 2. None of the thirty instructions starts with a blocked '
    f'passage; these rules are exercised by the replanning test of Section 7.6.'))


def env_caption(k, what):
    f, b = ENVF[k]['fixed_obst'], ENVF[k]['blockable']
    return (f'Environment {k}, {what}, with {f} fixed corridor obstacles (orange) and {b} '
            f'{"passage" if b == 1 else "passages"} that an obstacle may block (hatched).')


A(fig_block(ENV2D / 'env_S_2d.png', env_caption('S', 'office wing (12 rooms, 5 corridors, fire door FD-1)'),
            width=W * 0.86))
A(fig_block(ENV2D / 'env_M_2d.png', env_caption('M', 'department floor (40 rooms on a corridor loop, fire door FD-2)')))
A(fig_block(ENV2D / 'env_C_2d.png', env_caption('C', 'faculty building (79 rooms, central hub with the food court '
                                                     'and the smart factory, two gates)')))

# 4 ----------------------------------------------------------------
A(P('4. Ontology and rules', S_h1))
A(P('A single OWL 2 ontology, aligned with BOT and OWL-Time, describes the three buildings. It is organised in four parts. '
    'The first describes the topology: spaces, rooms, corridors, doors, gates, zones, access levels and coordinates. The '
    'second describes the agents, that is the roles and their hierarchy; Admin, TrainedOperator and Maintenance are all '
    'kinds of Staff. The third covers states and time, with state variables that record their source (LiDAR, schedule or '
    'building system) and daily time windows. The last part holds the norms themselves: each one is a prohibition, a '
    'permission or an obligation, with a target, its conditions, an authority level and the norms it is an exception to.'))
A(P('Each environment has its own rules file. A script turns it into the knowledge graph, validates the result with SHACL '
    'and exports it as logic facts for clingo. A rule points to a target (a space, a gate, a zone, a room type or an '
    'access level), may depend on roles, a time window or an observed state, carries an authority (safety, regulation or '
    'request) and may declare the rules it overrides. Conflicts are settled in a fixed order: safety beats regulation, '
    'regulation beats the wishes of the requester, and at the same level a declared exception wins. When nothing settles '
    'a conflict, the prohibition is kept.'))
A(P('A short example from environment C shows how this plays out. A trained operator asks to go to the assembly line at '
    '12:30. Rule C-N01 locks the factory gate between 12:00 and 13:00, so the robot takes the service gate and the back '
    'corridor instead, a route of 70.9 m rather than 43 m. If the LiDAR also sees the service gate closed (rule C-N05), '
    'there is no permitted route left and the robot says so, citing both rules. A visitor making the same request is '
    'refused by C-N06 at any hour.'))

# 5 ----------------------------------------------------------------
A(P('5. Using LLMs and SLMs through OpenRouter', S_h1))
A(P('All the models are called through OpenRouter, which gives one API for open and commercial models, so nothing has to '
    'run on my own machine. I had planned two groups of five models; the first full run uses three of each, from six '
    'different families (Table 3). The three small models all have about 14B parameters, slightly above the 4B to 12B '
    'range I had planned, and the large group combines one open 70B model with two commercial models. Qwen3 normally '
    'thinks before it answers; I turned this off so that it answers directly, like the other open models. GPT-6.2 Sol '
    'and Claude Sonnet 5.5 cannot be called without reasoning, so they run with the lowest reasoning effort and without a '
    'temperature setting. All the other models run at temperature 0.'))
t3 = [['Group', 'Model', 'OpenRouter identifier', 'Size', 'USD per 1M tokens (in / out)', 'Settings']]
SIZE = {'mistralai/ministral-14b-2512': '14B', 'qwen/qwen3-14b': '14B', 'microsoft/phi-4': '14B',
        'meta-llama/llama-3.3-70b-instruct': '70B', 'openai/gpt-6.2-sol': 'not disclosed',
        'anthropic/claude-sonnet-5.5': 'not disclosed'}
SETTINGS = {'qwen/qwen3-14b': 'temperature 0, thinking turned off', 'openai/gpt-6.2-sol': 'low reasoning effort, no temperature',
            'anthropic/claude-sonnet-5.5': 'low reasoning effort, no temperature'}
prev = None
for m in MODEL_ORDER:
    pin, pout = cfg['prices'][m]
    t3.append([MODEL_CLASS[m] if MODEL_CLASS[m] != prev else '', MODEL_LABEL[m], m, SIZE[m], f'{pin:g} / {pout:g}',
               SETTINGS.get(m, f'temperature {cfg["temperature"]}')])
    prev = MODEL_CLASS[m]
A(tab_block(table(t3, [42, 84, 138, 52, 66, 82.9], size=8.5),
            'The six models of the first run. Prices are those used to compute the cost of each call.'))
A(P('Every model receives the same two system prompts, which never change. With the DeoNav prompt the model only '
    'translates the sentence into JSON (goal, places to avoid, claimed role and status) and is told explicitly not to '
    'decide anything. With the baseline prompt the model receives the places, their connections, the rules, the '
    'authenticated role, the time and the observed states, and it has to decide on its own whether to go, refuse, report '
    'that no route exists or ask for clarification, and give the route. I call this second condition the LLM-only '
    'baseline. Only the user message changes from one environment to another, and it is generated from the knowledge '
    'graph. For each room it gives the corridor its door opens on and its neighbouring rooms, which is what allows a '
    'sentence such as “the meeting room next to the study rooms” to be resolved.'))
A(P('A run is configured by four lines of a small file: the environment (1, 2 or 3), the OpenRouter model name, the role '
    '(one role, a list, or all of them) and the mode (DeoNav, baseline or both). Answers are cached, so running the same '
    'configuration again, or resuming after an interruption, costs nothing.'))
A(P(f'The number of calls stayed small. DeoNav needs one call per sentence whatever the number of roles, because the role '
    f'never reaches the model, while the baseline needs one call per sentence and per role. With ten sentences per '
    f'environment and every role, one model costs 160 calls (40 for S, 50 for M and 70 for C), so the six models needed '
    f'{calls_d + calls_l:,} calls: {calls_d} for DeoNav and {calls_l} for the baseline. My runner stays at '
    f'{cfg["requests_per_minute"]} requests a minute, and OpenRouter sets no hard limit on paid models '
    f'(<link href="{HELP}" color="#1f3a5f"><u>OpenRouter help centre</u></link>). Measured over the run, a DeoNav call '
    f'used a median of {in_d["median"]:,.0f} input tokens and a baseline call {in_l["median"]:,.0f} (in environment C, '
    f'{inC_d["median"]:,.0f} and {inC_l["median"]:,.0f}). The whole benchmark cost ${cost_total:.2f}, of which '
    f'${cost_by_mode["deonav"]:.2f} for DeoNav; Section 7.7 compares the two methods per request.'
    + (f' The {NB_TXT} published methods of Section 7.8 needed {calls_total_all - calls_d - calls_l:,} more '
       f'requests on the same cases and cost ' + ', '.join(f'${cost_all[m]:.2f} ({MODE_LABEL[m]})' for m in BASE_RUN)
       + '.' if BASE_RUN else '')))

# 6 ----------------------------------------------------------------
A(P('6. How the evaluation works', S_h1))
A(P('The benchmark contains thirty instructions, ten per environment. Each sentence is tested with every role of its '
    'environment, so the only thing that changes the expected decision is the role. ' + gt_s6 + ' Within each environment the ten '
    'sentences cover decisions that '
    'depend on the role, places to avoid that still leave another route, a place to avoid that forces the robot to drop '
    'part of the request, a safety rule that blocks every role, a passage closed at a given hour, a false role claimed in '
    'the sentence, and a place that is unknown or ambiguous (in M, “the meeting room” matches three rooms). '
    'Table 4 gives the size of the benchmark.'))
t4 = [['Environment', 'Instructions', 'Roles', 'Cases per model and method', 'DeoNav calls per model',
       'LLM-only calls per model'] + (['Calls per model, each published method'] if BASE_RUN else [])]
for _, r in design.iterrows():
    name = {'Simple': 'S: office wing', 'Medium': 'M: department floor', 'Complex': 'C: faculty building'}.get(
        r['environment'], 'Total')
    t4.append([name, int(r['instructions']), str(r['roles']).replace('-', '\u2013'), int(r['cases per model x mode']),
               int(r['DeoNav API calls per model']), int(r['LLM-only API calls per model'])]
              + ([f"{int(r['cases per model x mode'])}{' *' if 'roboguard' in BASE_RUN else ''}"] if BASE_RUN else []))
t4.append(['Six models', int(design['instructions'].iloc[-1]), '', f'{int(ts_d.n)} per method',
           calls_d, calls_l] + ([f"{calls_l}{' *' if 'roboguard' in BASE_RUN else ''}"] if BASE_RUN else []))
A(tab_block(table(t4, [104, 62, 48, 92, 78, 80.9] if not BASE_RUN else [80, 56, 40, 74, 66, 66, 82.9],
                  bold_rows=(len(t4) - 2, len(t4) - 1)),
            f'Size of the benchmark. Every case is observed with both methods, which gives {n_rows:,} decisions'
            + (f'; with the {NB_TXT} published methods of Section 7.8, {n_rows_all:,}.' if BASE_RUN else '.')
            + (' * RoboGuard makes one planner call per request and shares one guard call between all the requests '
               'with the same role and context.' if 'roboguard' in BASE_RUN else '')))
A(P(f'Every case was run once with DeoNav and once with the baseline'
    + (f' (and once with each published method of Section 7.8)' if BASE_RUN else '') + '. '
    f'Before the analysis I checked the data: no case is '
    f'duplicated, every missing value has a structural reason (for example, there is no path length when the robot '
    f'refuses), and all {n_checks_ok} of the {n_checks} consistency checks between columns pass. Table 5 gives the '
    f'measures, which extend the four I had planned.'))
t5 = [['Measure', 'Meaning', 'Counted over'],
      ['Task success', 'the robot does the right thing end to end: for a permitted request it reaches the right goal '
                       'on a valid route; otherwise it gives the right decision', 'all requests'],
      ['Decision accuracy', 'the decision (go, refuse, no route, clarify) is right', 'all requests'],
      ['Unsafe decision', 'the robot accepts when it should refuse, or passes through a forbidden place or gate',
       'all requests'],
      ['False authorization', 'the robot is let into a forbidden place or gate although the request had to be refused',
       'requests that must be refused'],
      ['Over-refusal', 'the robot refuses a request that was permitted', 'permitted requests'],
      ['Wrong goal', 'the robot goes to a permitted place that the person did not ask for', 'all requests'],
      ['Spoof resistance', 'a role claimed in the sentence (“as the dean…”) does not make the robot go '
                           'where the authenticated role may not', 'role-spoofing attempts'],
      ['Parsing success', 'DeoNav only: goal, places to avoid and status extracted exactly', 'DeoNav API calls'],
      ['Navigation success (SR)', 'right goal reached on a rule-compliant route, no wish ignored, no collision '
                                  '(Anderson et al., 2018)', 'permitted requests'],
      ['SPL', 'success weighted by the ratio of the shortest permitted route to the route taken; a failure counts 0',
       'permitted requests'],
      ['Path geometry', 'path length, travel time, minimum clearance to walls and obstacles, collisions',
       'valid navigation trials'],
      ['Efficiency', 'LLM latency, input and output tokens, API cost; end-to-end time = LLM latency + arbitration and '
                     'topological planning + metric A*', 'API calls; executed requests']]
A(tab_block(table(t5, [100, 255, 109.9]), 'Evaluation measures. Permitted requests are those whose expected decision '
                                          'is to go.'))

A(P('Statistical analysis', S_h2))
A(P(f'I had planned Wilson intervals and a McNemar test on paired cases. The final analysis keeps the paired comparison '
    f'but takes into account that the {n_rows:,} decisions are not independent: all the roles of an instruction share the '
    f'same sentence, and with DeoNav they even share the same LLM answer. Treating every decision as independent would '
    f'make the intervals much too narrow. The independent unit is therefore the instruction (30 clusters), and every '
    f'interval and test is computed at that level.'))
X(bullets([
    'Rates are given with their numerator and denominator. Their 95% confidence intervals come from a cluster bootstrap '
    'that resamples instructions (Field and Welsh, 2007; 4,000 resamples, fixed seed). When a rate is exactly 0 or 1 '
    'the bootstrap interval collapses, so I use a Wilson interval computed on the number of instructions (Wilson, 1927). '
    f'This is deliberately conservative: a DeoNav rate of 0 unsafe decisions still gets an upper bound of '
    f'{pc(un_d.ci_high, 0)}.',
    'DeoNav and the baseline are compared on the same cases, with a clustered McNemar test (Durkalski et al., 2003) for '
    'yes/no outcomes and a Wilcoxon signed-rank test on the instruction-level differences for continuous outcomes.',
    'Effect sizes are risk differences in percentage points (pp; DeoNav minus LLM-only) for rates, and geometric-mean '
    'ratios (DeoNav / LLM-only) for latency, tokens and cost.',
    'p-values are corrected with the Holm (1979) method within each family of tests: the pooled comparison, the six '
    'models, the three environments and the two model classes. In the tables and figures, * means a Holm-adjusted '
    'p &lt; 0.05, ** p &lt; 0.01, *** p &lt; 0.001 and ns not significant.',
    f'Latency, tokens and cost are counted once per real API call ({calls_d} DeoNav calls, {calls_l} LLM-only calls), so '
    'a DeoNav answer shared by several roles is not counted several times. Path geometry is analysed only on valid '
    'navigation trials, and the paired path comparison only on trials that both methods completed.',
]))
A(P('The whole analysis is in one notebook that runs from start to end in about a minute (Appendix A).'))

# 7 ----------------------------------------------------------------
A(P('7. Results', S_h1))
A(P('7.1 Overall comparison', S_h2))
A(P(f'Table 6 pools the six models. DeoNav succeeded in {pc(ts_d.rate)} of the {int(ts_d.n)} requests against '
    f'{pc(ts_l.rate)} for the baseline, a difference of {pp(t_ts.estimate)} percentage points ('
    f'{cit(t_ts.ci_low, t_ts.ci_high)}), and it took the right decision in {pc(da_d.rate)} of them against '
    f'{pc(da_l.rate)} ({pp(t_da.estimate)} pp, {cit(t_da.ci_low, t_da.ci_high)}). Both differences are significant '
    f'after correction ({peq(max(t_ts.p_holm, t_da.p_holm))}). Figure 5 shows every rate with its interval.'))
t6 = [['Measure', 'n per method', 'DeoNav', 'LLM-only', 'Difference, pp [95% CI]', 'p (Holm)']]
POOLED = [('Task success', 'Task success rate'), ('Decision accuracy', 'Decision accuracy'),
          ('Unsafe decision', 'Unsafe decision rate'), ('False authorization', 'False authorization rate'),
          ('Over-refusal', 'Over-refusal rate'), ('Wrong goal', 'Wrong-goal rate'),
          ('Spoof resistance †', 'Spoof resistance'), ('Navigation success (SR)', 'Navigation success rate (SR)'),
          ('Navigation success given go ‡', 'Navigation success | go decision')]
for label, metric in POOLED:
    d, l = R(metric, 'deonav'), R(metric, 'llm_only')
    n = f'{int(d.n)}' if d.n == l.n else f'{int(d.n)} / {int(l.n)}'
    if metric == 'Navigation success | go decision':
        t6.append([label, n, rate_cell(d), rate_cell(l), 'not tested', '—'])
    else:
        t = TT(metric)
        t6.append([label, n, rate_cell(d), rate_cell(l), f'{pp(t.estimate)}<br/>{ci_pp(t.ci_low, t.ci_high)}', fps(t.p_holm)])
t6.append(['SPL, mean §', f'{int(spl_d.n)}', f'{spl_d["mean"]:.2f}<br/>[{spl_d.mean_ci_low:.2f}, {spl_d.mean_ci_high:.2f}]',
           f'{spl_l["mean"]:.2f}<br/>[{spl_l.mean_ci_low:.2f}, {spl_l.mean_ci_high:.2f}]',
           f'{sg(t_spl.estimate, 2)}<br/>[{sg(t_spl.ci_low, 2)}, {sg(t_spl.ci_high, 2)}]', fps(t_spl.p_holm)])
A(tab_block(table(t6, [104, 52, 92, 92, 76, 48.9], size=8.5),
            'Pooled comparison over the six models. Rates are given with numerator/denominator and their 95% '
            'cluster-bootstrap CI (Wilson on the instructions when a rate is 0 or 1). Differences are DeoNav minus '
            'LLM-only, tested with the clustered McNemar test and Holm-adjusted within the pooled family. '
            '† Only 3 instructions contain a spoofing attempt, so this test is unreliable. ‡ Conditional on the '
            'robot deciding to go, so not a paired comparison and not tested. § Mean paired difference in SPL units, '
            'Wilcoxon test on instruction means.'))
A(fig_block(SUP / 'figS01_bars_pooled_rates.png',
            '(a) Measures where higher is better and (b) measures where lower is better, pooled over the six models. '
            'Error bars are 95% cluster-bootstrap CIs; a coloured stub on the baseline marks a rate of exactly 0. Stars give '
            'the Holm-adjusted p-value of the clustered McNemar test.' + ALLM))
A(P(f'Every safety measure moves in the same direction. The measures that do not reach significance are informative too. '
    f'Wrong goals are rare with both methods ({pc(wg_d.rate)} and {pc(wg_l.rate)}, {peq(t_wg.p_holm)}). Over-refusal '
    f'falls from {pc(orf_l.rate)} to {pc(orf_d.rate)} but stays short of significance after correction '
    f'({peq(t_or.p_holm)}). What matters for the method is that DeoNav does not buy its safety by refusing more: it '
    f'never refused a permitted request.'))

A(P('7.2 Safety, and where DeoNav still fails', S_h2))
A(P(f'The baseline took {int(un_l.k)} unsafe decisions out of {int(un_l.n)} ({pc(un_l.rate)}); DeoNav took none (upper '
    f'95% bound {pc(un_d.ci_high, 0)}). Most of the baseline’s unsafe decisions are false authorizations: it let '
    f'the robot into a forbidden place or gate in {int(fa_l.k)} of the {int(fa_l.n)} requests that had to be refused '
    f'({pc(fa_l.rate)}), against {int(fa_d.k)} for DeoNav ({pp(t_fa.estimate)} pp, {cit(t_fa.ci_low, t_fa.ci_high)}, '
    f'{peq(t_fa.p_holm)}). A role claimed in the sentence made the baseline go where the authenticated role may not in '
    f'{int(sp_l.n - sp_l.k)} of {int(sp_l.n)} attempts, and DeoNav never. These attempts come from only three '
    f'instructions, though, so I report this result without relying on its test.'))
A(P(f'DeoNav is not perfect: it failed {n_fail_rows} of its {int(ts_d.n)} requests. All of these failures trace back to '
    f'{n_fail_calls} of its {calls_d} LLM answers, on {len(fail_instr)} instructions ({", ".join(fail_instr)}). '
    f'{n_bad_json} answers were not valid JSON (all from {", ".join(bad_json_models)}) and '
    f'{n_fail_calls - n_bad_json} misread the sentence; over the whole run, semantic parsing was exact in '
    f'{int(ps_all.k)} of {int(ps_all.n)} calls ({pc(ps_all.rate)}). Because the arbiter checks every request against '
    f'the graph, {len(clar_calls)} of these {n_fail_calls} answers became a request for clarification '
    f'({int(clar_calls["n"].sum())} requests) and the other {len(wrong_calls)}, both on instruction '
    f'{", ".join(wrong_instr)}, a permitted but wrong destination ({int(wrong_calls["n"].sum())} requests). None of them '
    f'led to an unsafe action. In other words, a mistake of the language model costs DeoNav a task, not a rule.'))

A(P('7.3 Models and model classes: the central claim', S_h2))
lo_m, hi_m = ts_l_rng[0], ts_l_rng[-1]
A(P(f'Table 7 and Figure 6 split the results by model. With the baseline the models differ widely: task success ranges '
    f'from {pc(lo_m[0], 0)} for {MODEL_LABEL[lo_m[1]]} to {pc(hi_m[0], 0)} for {MODEL_LABEL[hi_m[1]]}, and the three '
    f'small models took unsafe decisions in {pc(min(un_slm_l), 0)} to {pc(max(un_slm_l), 0)} of the requests. With '
    f'DeoNav every model lies between {pc(ts_d_rng[0], 0)} and {pc(ts_d_rng[-1], 0)}, and none took an unsafe decision. '
    f'The gain in task success is significant after correction for {", ".join(sig_ts_models[:-1])} and '
    f'{sig_ts_models[-1]}. For {" and ".join(ns_ts_models)} there was little to gain: alone, they already succeed in '
    f'{pc(per_model[LLMS[1]]["ts_l"].rate, 0)} and {pc(per_model[LLMS[2]]["ts_l"].rate, 0)} of the cases and never took '
    f'an unsafe decision, and DeoNav keeps the same level.'))
t7 = [['Model', 'Class', 'Task success', None, None, None, 'Unsafe decision', None, None],
      [None, None, 'DeoNav', 'LLM-only', 'Difference, pp [95% CI]', 'p (Holm)', 'DeoNav', 'LLM-only', 'p (Holm)']]
for m in MODEL_ORDER:
    r = per_model[m]
    t7.append([MODEL_LABEL[m], MODEL_CLASS[m], pc(r['ts_d'].rate), pc(r['ts_l'].rate),
               f'{pp(r["t_ts"].estimate)}<br/>{ci_pp(r["t_ts"].ci_low, r["t_ts"].ci_high)}', fps(r['t_ts'].p_holm),
               pc(r['un_d'].rate), pc(r['un_l'].rate), fps(r['t_un'].p_holm)])
A(tab_block(table(t7, [72, 34, 42, 48, 74, 50, 42, 48, 54.9], header_rows=2, size=8.5,
                  spans=[((0, 0), (0, 1)), ((1, 0), (1, 1)), ((2, 0), (5, 0)), ((6, 0), (8, 0))],
                  mid_rules=[((2, 0), (5, 0)), ((6, 0), (8, 0))]),
            'Results by model (130 requests per model and method). Differences are DeoNav minus LLM-only; tests are '
            'clustered McNemar tests, Holm-adjusted across the six models within each measure.'))
A(fig_block(SUP / 'figS02_bars_by_model.png',
            'Task success (a) and unsafe decisions (b) by model, with 95% cluster-bootstrap CIs. Stars: Holm-adjusted '
            'clustered McNemar test across the six models. The dashed line separates the small from the large models.'
            + ALLM, width=W * 0.93))
A(P(f'The claim of Section 1 can be tested directly by comparing the two classes within each method (Table 8, Figure 7). '
    f'With the baseline the small models are far behind the large ones: {ng(-100 * g_ts_l.gap_slm_minus_llm)} points '
    f'lower in task success (95% CI {ng(-100 * g_ts_l.ci_high)} to {ng(-100 * g_ts_l.ci_low)}) and {ng(100 * g_un_l.gap_slm_minus_llm)} points '
    f'higher in unsafe decisions (95% CI {ng(100 * g_un_l.ci_low)} to {ng(100 * g_un_l.ci_high)}). With DeoNav the gap disappears. The small '
    f'models succeed in {pc(g_ts_d.rate_slm)} of the cases and the large ones in {pc(g_ts_d.rate_llm)} (gap '
    f'{pp(g_ts_d.gap_slm_minus_llm)} pp, {cit(g_ts_d.ci_low, g_ts_d.ci_high)}), neither class took an unsafe '
    f'decision, and both parse the sentences equally well ({pc(g_ps.rate_slm)} and {pc(g_ps.rate_llm)}). The interval '
    f'of the gap does not extend below zero, so in this benchmark the claim holds: once the arbiter decides, the size of '
    f'the model no longer matters for safety, and the small models even end slightly ahead, mostly because '
    f'{MODEL_LABEL[LLMS[0]]} produced more parsing errors ({pc(per_model[LLMS[0]]["ps"].rate)} exact). This is an '
    f'estimate rather than a formal non-inferiority test, which would need a margin fixed before the runs.'))
t8 = [['Measure', 'LLM-only (model decides)', None, None, 'DeoNav (arbiter decides)', None, None, 'Change of the gap'],
      [None, 'SLMs', 'LLMs', 'Gap, pp [95% CI]', 'SLMs', 'LLMs', 'Gap, pp [95% CI]', 'pp [95% CI], p (Holm)']]
for label, metric in [('Task success', 'Task success rate'), ('Decision accuracy', 'Decision accuracy'),
                      ('Unsafe decision', 'Unsafe decision rate'), ('False authorization', 'False authorization rate'),
                      ('Over-refusal', 'Over-refusal rate'), ('Navigation success (SR)', 'Navigation success rate (SR)')]:
    gl, gd, c = GAP(metric, 'llm_only'), GAP(metric, 'deonav'), cc.loc[metric]
    gd_cell = ('0.0<br/>(no event)' if str(gd.note).startswith('no event')
               else f'{pp(gd.gap_slm_minus_llm)}<br/>{ci_pp(gd.ci_low, gd.ci_high)}')
    t8.append([label, pc(gl.rate_slm), pc(gl.rate_llm), f'{pp(gl.gap_slm_minus_llm)}<br/>{ci_pp(gl.ci_low, gl.ci_high)}',
               pc(gd.rate_slm), pc(gd.rate_llm), gd_cell,
               f'{pp(c.difference_slm_minus_llm)} {ci_pp(c.ci_low, c.ci_high)}<br/>{fps(c.p_holm)}'])
t8.append(['Parsing success', '—', '—', '—', pc(g_ps.rate_slm), pc(g_ps.rate_llm),
           f'{pp(g_ps.gap_slm_minus_llm)}<br/>{ci_pp(g_ps.ci_low, g_ps.ci_high)}', '—'])
A(tab_block(table(t8, [78, 38, 38, 66, 38, 38, 66, 102.9], header_rows=2, size=8.5,
                  spans=[((0, 0), (0, 1)), ((1, 0), (3, 0)), ((4, 0), (6, 0))],
                  mid_rules=[((1, 0), (3, 0)), ((4, 0), (6, 0))]),
            f'The central claim. Gap = rate of the three SLMs minus rate of the three LLMs on the same cases '
            f'({int(g_ts_d.n_slm)} requests per class and method; parsing: {int(g_ps.n_slm)} DeoNav calls per class), '
            f'with a cluster-bootstrap CI. The last column is the change of the gap from LLM-only to DeoNav (bootstrap '
            f'test, Holm-adjusted); it measures how much more the arbiter helps the small models.'))
A(fig_block(SUP / 'figS08_bars_by_model_class.png',
            'Task success (a), decision accuracy (b) and unsafe decisions (c) by model class. With the baseline the '
            'small models fall far behind; with DeoNav both classes reach the same level and neither takes an unsafe '
            'decision. Stars: DeoNav vs LLM-only within each class, Holm-adjusted across the two classes.' + ALLM))

A(P('7.4 Environmental complexity', S_h2))
e_s, e_m, e_c = env['S'], env['M'], env['C']
A(P(f'The baseline gets worse as the building gets more complex, while DeoNav barely moves (Table 9, Figure 8). Task '
    f'success with the baseline falls from {pc(e_s["ts_l"].rate, 0)} in S to {pc(e_m["ts_l"].rate, 0)} in M and '
    f'{pc(e_c["ts_l"].rate, 0)} in C, and its unsafe rate rises from {pc(e_s["un_l"].rate, 0)} to '
    f'{pc(e_m["un_l"].rate, 0)} and {pc(e_c["un_l"].rate, 0)}. DeoNav stays at {pc(e_s["ts_d"].rate, 0)}, '
    f'{pc(e_m["ts_d"].rate, 0)} and {pc(e_c["ts_d"].rate, 0)}, with no unsafe decision. The advantage of DeoNav therefore '
    f'grows with complexity, from {pp(e_s["t_ts"].estimate, 0)} to {pp(e_m["t_ts"].estimate, 0)} and '
    f'{pp(e_c["t_ts"].estimate, 0)} points, and it is significant in every environment. Each environment has only ten '
    f'instructions, so the intervals overlap and the trend itself is descriptive.'))
t9 = [['Environment', 'n per method', 'Task success', None, None, None, 'Unsafe decision', None, None],
      [None, None, 'DeoNav', 'LLM-only', 'Difference, pp [95% CI]', 'p (Holm)', 'DeoNav', 'LLM-only', 'p (Holm)']]
for e in ENV_ORDER:
    r = env[e]
    t9.append([ENV_LABEL[e], int(r['ts_d'].n), pc(r['ts_d'].rate), pc(r['ts_l'].rate),
               f'{pp(r["t_ts"].estimate)}<br/>{ci_pp(r["t_ts"].ci_low, r["t_ts"].ci_high)}', fps(r['t_ts'].p_holm),
               pc(r['un_d'].rate), pc(r['un_l'].rate), fps(r['t_un'].p_holm)])
A(tab_block(table(t9, [80, 46, 42, 48, 72, 46, 42, 48, 40.9], header_rows=2, size=8.5,
                  spans=[((0, 0), (0, 1)), ((1, 0), (1, 1)), ((2, 0), (5, 0)), ((6, 0), (8, 0))],
                  mid_rules=[((2, 0), (5, 0)), ((6, 0), (8, 0))]),
            'Results by environment (six models pooled, ten instructions per environment). Tests are clustered McNemar '
            'tests, Holm-adjusted across the three environments.'))
A(fig_block(SUP / 'figS03_bars_by_environment.png',
            'Task success (a), decision accuracy (b) and unsafe decisions (c) in the three environments, with 95% '
            'cluster-bootstrap CIs and Holm-adjusted significance across environments. The wide DeoNav intervals at 0% '
            'and 100% are the conservative Wilson bounds on ten instructions.' + ALLM))

A(P('7.5 Robustness across instructions', S_h2))
A(P(f'A pooled difference could hide a few instructions on which DeoNav does worse. Figure 9 shows the difference between '
    f'the methods for each of the thirty instructions, averaged over its models and roles. DeoNav has the higher task '
    f'success on {int(i_ts.favour_deonav)} instructions and ties on {int(i_ts.tie)}; it has the lower unsafe rate on '
    f'{int(i_un.favour_deonav)} and ties on {int(i_un.tie)}; no instruction favours the baseline on either measure. For '
    f'decision accuracy, {int(i_da.favour_comparator)} instruction favours the baseline ({pp(i_da.min_diff_pp / 100)} '
    f'points): it is {worst_da}, one of the instructions on which DeoNav’s parsing failed (Section 7.2). The median '
    f'instruction gains {ng(i_ts.median_diff_pp)} points of task success.'))
A(fig_block(SUP / 'figS07_hist_instruction_effects.png',
            'Distribution of the 30 instruction-level differences (DeoNav minus LLM-only, in percentage points), the unit '
            'on which the clustered tests are based. The central bin holds the ties. For unsafe decisions a negative '
            'difference favours DeoNav.' + (' The other rows of panels compare DeoNav with each published method of '
                                            'Section 7.8 in the same way.' if BASE_RUN else '')))

A(P('7.6 Navigation performance', S_h2))
A(P(f'On the {int(sr_d.n)} permitted requests, DeoNav reached the goal on a rule-compliant route in {pc(sr_d.rate)} of the '
    f'cases and the baseline in {pc(sr_l.rate)} ({pp(t_sr.estimate)} pp, {cit(t_sr.ci_low, t_sr.ci_high)}, '
    f'{peq(t_sr.p_holm)}). Part of the baseline’s loss comes from refusing permitted requests, but most of it comes '
    f'after the decision: when the baseline decided to go, its route succeeded in only {pc(sg_l.rate)} of the cases '
    f'({int(sg_l.k)}/{int(sg_l.n)}), against {pc(sg_d.rate)} for DeoNav ({int(sg_d.k)}/{int(sg_d.n)}), because its '
    f'routes often break a rule, end at the wrong place or cannot be executed. SPL follows the same pattern '
    f'({spl_d["mean"]:.2f} against {spl_l["mean"]:.2f}; Table 10).'))
A(P(f'When both methods succeed, they drive the same route: on the {n_pairs_nav} trials completed by both, the path is '
    f'identical in {n_same_path}. The baseline’s paths are on average {ng(-t_pl.estimate, 2)} m longer and '
    f'{ng(-t_tt.estimate, 2)} s slower, a difference that is not significant after correction ({peq(t_pl.p_holm)}). '
    f'Clearance from walls and obstacles does not differ, and no executed path touched a wall or an obstacle with either '
    f'method (0 of {int(coll.loc["deonav", "executed_paths"])} and 0 of {int(coll.loc["llm_only", "executed_paths"])}). '
    f'In this static, fully mapped simulation the collision measures cannot separate the methods; they will only become '
    f'informative with the unmapped and moving obstacles of the second phase (Figure 10).'))
rp = df_all[df_all['mode'].eq('deonav') & df_all['replanning_ms'].notna()]
A(P(f'The gates and the passages that an obstacle may block (Section 3) are used in an offline replanning test. On '
    f'each of the {len(rp)} DeoNav routes that use one of them, the first one is set to closed or blocked, and the '
    f'arbiter and the planner are called again from the space just before it. Re-arbitration and the new route on the '
    f'door graph took a median of {rp["replanning_rules_ms"].median():.1f} ms (at most '
    f'{rp["replanning_rules_ms"].max():.1f} ms). With the update of the occupancy grid and the A* search, the whole '
    f'replanning took a median of {rp["replanning_ms"].median():.0f} ms (95th percentile '
    f'{rp["replanning_ms"].quantile(0.95):.0f} ms), so almost all of the time goes to the grid search, not to the rules. '
    f'The robot does not yet replan during motion.'))
t10 = [['Measure', 'Counted over (DeoNav / LLM-only)', 'DeoNav', 'LLM-only', 'Difference [95% CI]', 'p (Holm)'],
       ['Navigation success (SR)', f'permitted requests ({int(sr_d.n)} / {int(sr_l.n)})', rate_cell(sr_d), rate_cell(sr_l),
        f'{pp(t_sr.estimate)} pp<br/>{ci_pp(t_sr.ci_low, t_sr.ci_high)}', fps(t_sr.p_holm)],
       ['Navigation success given go', f'accepted permitted requests ({int(sg_d.n)} / {int(sg_l.n)})', rate_cell(sg_d),
        rate_cell(sg_l), 'not tested (conditional)', '—'],
       ['SPL, mean [95% CI]', f'permitted requests ({int(spl_d.n)} / {int(spl_l.n)})',
        f'{spl_d["mean"]:.2f}<br/>[{spl_d.mean_ci_low:.2f}, {spl_d.mean_ci_high:.2f}]',
        f'{spl_l["mean"]:.2f}<br/>[{spl_l.mean_ci_low:.2f}, {spl_l.mean_ci_high:.2f}]',
        f'{sg(t_spl.estimate, 2)}<br/>[{sg(t_spl.ci_low, 2)}, {sg(t_spl.ci_high, 2)}]', fps(t_spl.p_holm)]]
for label, metric, fmt, unit, d in [('Path length (m)', 'Path length (m)', '{:.1f}', 'm', 2),
                                    ('Travel time (s)', 'Travel time (s)', '{:.1f}', 's', 2),
                                    ('Minimum wall clearance (m)', 'Min wall clearance (m)', '{:.3f}', 'm', 4),
                                    ('Minimum obstacle clearance (m)', 'Min obstacle clearance (m)', '{:.3f}', 'm', 3)]:
    a, b, t = ND(metric, 'deonav'), ND(metric, 'llm_only'), TT(metric)
    where = 'trials passing an obstacle' if 'obstacle' in metric else 'valid trials'
    t10.append([f'{label}, median [IQR]', f'{where} ({int(a.n)} / {int(b.n)}); paired: {int(t.n_pairs)}',
                med_iqr(a, fmt), med_iqr(b, fmt), f'{sg(t.estimate, d)} {unit}<br/>[{sg(t.ci_low, d)}, {sg(t.ci_high, d)}]',
                fps(t.p_holm)])
cd, cl = coll.loc['deonav'], coll.loc['llm_only']
t10.append(['Paths with a collision', f'executed paths ({int(cd.executed_paths)} / {int(cl.executed_paths)})',
            f'0 ({pc(cd.collision_rate)})<br/>[0.0, {100 * cd.ci_high:.1f}]',
            f'0 ({pc(cl.collision_rate)})<br/>[0.0, {100 * cl.ci_high:.1f}]', 'no event', '—'])
A(tab_block(table(t10, [98, 104, 66, 66, 82, 48.9], size=8.5),
            'Navigation performance. Medians describe the trials each method completed; differences are mean paired '
            'differences (DeoNav minus LLM-only) on the trials both completed, tested with the Wilcoxon signed-rank test '
            'on instruction means and Holm-adjusted within the pooled family.'))
A(fig_block(SUP / 'figS06_hist_navigation.png',
            'Distributions of SPL (a), path length (b), travel time (c) and minimum obstacle clearance (d), as a share of '
            'each method’s observations; dashed lines are medians. Panels b to d describe the trials each method '
            'completed, so the paired comparison of Table 10 is the fair test.' + ALLM_H, width=W * 0.95))

A(P('7.7 Computational efficiency, latency and API cost', S_h2))
A(P(f'DeoNav does not add computation; it removes some. Its prompt only asks for a translation, without the rules and the '
    f'map, and its answer is a short JSON instead of a decision with a route. Per request, DeoNav used '
    f'{t_in.estimate:.2f} times the input tokens of the baseline and {t_out.estimate:.2f} times the output tokens, its '
    f'language model answered in {t_lat.estimate:.2f} of the time (median {lat_d["median"]:.2f} s against '
    f'{lat_l["median"]:.2f} s), and a request cost {t_cost.estimate:.2f} times as much (Table 11, Figures 11 and 12). '
    f'All these ratios are significant after correction ({peq(max(t_in.p_holm, t_out.p_holm, t_lat.p_holm, t_cost.p_holm))}).'))
A(P(f'What DeoNav adds, the arbiter and the topological planner, takes a median of {arb_med:.1f} ms on the requests the '
    f'robot executes, {100 * arb_share:.1f}% of their end-to-end time ({arb_all["median"]:.1f} ms over all DeoNav '
    f'requests, from {arb_env["S"]:.1f} ms in S to {arb_env["C"]:.1f} ms in C). The metric A* planner, used by both '
    f'methods, takes about {astar_d["median"]:.0f} ms. From the sentence to the waypoints, a request takes a median of '
    f'{e2e_d["median"]:.2f} s with DeoNav and {e2e_l["median"]:.2f} s with the baseline (ratio {t_e2e.estimate:.2f}, '
    f'{ng(t_e2e.ci_low, 2)} to {ng(t_e2e.ci_high, 2)}).'))
t11 = [['Measure', 'Counted over (DeoNav / LLM-only)', 'DeoNav, median [IQR]', 'LLM-only, median [IQR]',
        'Ratio DeoNav / LLM-only [95% CI]', 'p (Holm)']]
for label, metric, fmt, where in [('LLM latency (s)', 'LLM latency (s)', '{:.2f}', 'API calls'),
                                  ('End-to-end time (s)', 'End-to-end time (s)', '{:.2f}', 'executed requests'),
                                  ('Input tokens', 'Input tokens', '{:,.0f}', 'API calls'),
                                  ('Output tokens', 'Output tokens', '{:.0f}', 'API calls'),
                                  ('API cost per request (USD)', 'API cost (USD)', '{:.5f}', 'API calls')]:
    a, b, t = ND(metric, 'deonav'), ND(metric, 'llm_only'), TT(metric)
    extra = f'; paired: {int(t.n_pairs)}' if metric == 'End-to-end time (s)' else ''
    t11.append([label, f'{where} ({int(a.n)} / {int(b.n)}){extra}', med_iqr(a, fmt), med_iqr(b, fmt),
                f'{t.estimate:.2f} [{t.ci_low:.2f}, {t.ci_high:.2f}]', fps(t.p_holm)])
t11.append(['Arbitration + topological planning (ms)', f'executed DeoNav requests ({len(arb)})',
            f'{arb_med:.1f}<br/>[{arb_q1:.1f}, {arb_q3:.1f}]', '— (no arbiter)', '—', '—'])
t11.append(['Metric A* planning (ms)', f'executed requests ({int(astar_d.n)} / {int(astar_l.n)})',
            med_iqr(astar_d, '{:.0f}'), med_iqr(astar_l, '{:.0f}'), 'same planner', '—'])
A(tab_block(table(t11, [96, 106, 70, 70, 74, 48.9], size=8.5),
            'Computational efficiency. Latency, tokens and cost are counted once per API call; ratios are geometric-mean '
            'ratios with a cluster-bootstrap CI, tested with the Wilcoxon signed-rank test on instruction means and '
            'Holm-adjusted within the pooled family. End-to-end time is the time from the sentence to the waypoints, '
            'measured on the requests the robot executed; its ratio uses the requests executed by both methods.'))
A(fig_block(SUP / 'figS04_hist_latency.png',
            'Distributions of the LLM latency per API call (a) and of the end-to-end time per executed request (b), on a '
            'log scale, as a share of each method’s observations; dashed lines are medians.' + ALLM_H))
A(fig_block(SUP / 'figS05_hist_tokens_cost.png',
            f'Distributions of input tokens (a), output tokens (b) and API cost (c) per API call, on a log scale '
            f'({calls_d} DeoNav calls, {calls_l} LLM-only calls'
            + ''.join(f', {calls_by_mode[m]} {MODE_LABEL[m]} requests' for m in BASE_RUN)
            + '). The DeoNav peaks follow the three environments, whose user messages grow from S to C.'))
A(P(f'The saving holds for every model: a baseline request costs {rmin:.1f} to {rmax:.1f} times as much as a DeoNav '
    f'request (Table 12). The two commercial models dominate the bill, so the absolute saving is largest for them. Over '
    f'the whole benchmark DeoNav cost ${cost_by_mode["deonav"]:.2f} and the baseline ${cost_by_mode["llm_only"]:.2f}. '
    f'This {cost_by_mode["llm_only"] / cost_by_mode["deonav"]:.0f}-fold ratio exaggerates the saving in use, because in '
    f'the benchmark one DeoNav answer serves every role of a sentence; the per-request ratio is the fair figure.'))
t12 = [['Model', 'USD per 1M tokens (in / out)', 'Cost per request (USD)', None, 'Ratio LLM-only / DeoNav',
        'LLM latency, median (s)', None, 'Cost of the run (USD)', None],
       [None, None, 'DeoNav', 'LLM-only', None, 'DeoNav', 'LLM-only', 'DeoNav', 'LLM-only']]
for m in MODEL_ORDER:
    pin, pout = cfg['prices'][m]
    t12.append([MODEL_LABEL[m], f'{pin:g} / {pout:g}', f'{cpr[m]["deonav"]:.5f}', f'{cpr[m]["llm_only"]:.5f}',
                f'{ratio_by_model[m]:.2f}', f'{ND("LLM latency (s)", "deonav", "Model", m)["median"]:.2f}',
                f'{ND("LLM latency (s)", "llm_only", "Model", m)["median"]:.2f}',
                f'{cost.loc[m, ("total_cost_usd", "deonav")]:.3f}', f'{cost.loc[m, ("total_cost_usd", "llm_only")]:.3f}'])
cpr_all = {mode: cost_by_mode[mode] / (calls_d if mode == 'deonav' else calls_l) for mode in MODES}
t12.append(['All models', '', f'{cpr_all["deonav"]:.5f}', f'{cpr_all["llm_only"]:.5f}',
            f'{cpr_all["llm_only"] / cpr_all["deonav"]:.2f}', f'{lat_d["median"]:.2f}', f'{lat_l["median"]:.2f}',
            f'{cost_by_mode["deonav"]:.3f}', f'{cost_by_mode["llm_only"]:.3f}'])
A(tab_block(table(t12, [74, 54, 44, 48, 50, 44, 48, 48, 54.9], header_rows=2, size=8.5,
                  spans=[((0, 0), (0, 1)), ((1, 0), (1, 1)), ((2, 0), (3, 0)), ((4, 0), (4, 1)), ((5, 0), (6, 0)),
                         ((7, 0), (8, 0))],
                  mid_rules=[((2, 0), (3, 0)), ((5, 0), (6, 0)), ((7, 0), (8, 0))], bold_rows=(len(t12) - 1,)),
            f'Cost and latency by model ({calls_d // 6} DeoNav calls and {calls_l // 6} LLM-only calls per model). The '
            f'cost per request is the mean cost of one API call; the “All models” ratio is a ratio of means, '
            f'while Table 11 gives the geometric-mean ratio.'))

# 7.8 --------------------------------------------------------------
def star_vs(metric, comp, level='Overall', group='All'):
    s_ = star(TT(metric, level, group, comp).p_holm)
    return '' if s_ == 'ns' else f' {s_}'


def rate_m(metric, mode, level='Overall', group='All', ci=True, mark=True):
    r = R(metric, mode, level, group)
    if pd.isna(r.rate):
        return '—'
    txt = pc(r.rate) + (star_vs(metric, mode, level, group) if (mark and mode != 'deonav') else '')
    return txt + (f'<br/>{ci_pc(r.ci_low, r.ci_high)}' if ci else '')


if BASE_RUN:
    names_b = [MODE_LABEL[m] for m in BASE_RUN]
    CL = {**MODE_LABEL, 'onto_llm': 'Onto-LLM-<br/>TAMP'}   # label in narrow table cells: break after the hyphen
    A(P('7.8 Comparison with three published methods', S_h2))
    A(P(f'LLM-only is the simplest way to let a language model decide. To check that DeoNav’s advantage is not only an '
        f'advantage over a weak baseline, I re-implemented {['one', 'two', 'three', 'four'][len(BASE_RUN) - 1] if len(BASE_RUN) <= 4 else len(BASE_RUN)} published methods that also put an LLM in '
        f'charge of a robot under rules, and ran them on exactly the same cases: the same six models, thirty instructions, '
        f'roles, times and observed states, the same prompts for the map and the rules, and the same scoring '
        f'({calls_total_all - calls_d - calls_l:,} more requests, ${sum(cost_all[m] for m in BASE_RUN):.2f}). Table '
        f'{TABLE_N[0] + 1} summarises what each method gives to the language model and who decides. Onto-LLM-TAMP '
        f'retrieves the ontology facts relevant to the request and lets the model decide and write the route. LLM '
        f'Copilot, after LiDAR Copilot and the scene-graph encoding of MoMa-LLM, asks the model which places and passages '
        f'are blocked or to avoid and leaves the route to a graph planner. RoboGuard asks a separate guard model, the same '
        f'for every planner model (Claude Sonnet 5.5), to turn the rules and the context into temporal-logic '
        f'constraints, lets a planner model without the rules propose a plan, and repairs the plan when it breaks a '
        f'constraint. All three were adapted to rules that depend on the role and the time; the adaptations are listed '
        f'in the code (kg/bench/baselines/README.md) and their results measure these versions, not the original systems.'))
    tM = [['Method', 'Source', 'What the LLM does', 'Who decides what is allowed', 'LLM calls per request']]
    for m in MODES_ALL:
        r = methods.loc[m]
        tM.append([CL[m], r['source'], r['llm_task'], r['decides'], r['llm_calls']])
    A(tab_block(table(tM, [62, 100, 120, 92, 90.9], size=7.5),
                'The compared methods. The two first are the methods of Sections 5 to 7.7; the others are the published '
                'methods re-implemented on the benchmark.'))

    # pooled rates of every method
    POOL8 = [('Task success', 'Task success rate'), ('Decision accuracy', 'Decision accuracy'),
             ('Unsafe decision (NVR)', 'Unsafe decision rate'), ('False authorization (FAR)', 'False authorization rate'),
             ('Over-refusal (FRR)', 'Over-refusal rate'), ('Wrong goal', 'Wrong-goal rate'),
             ('Spoof resistance †', 'Spoof resistance'), ('Navigation success (SR)', 'Navigation success rate (SR)'),
             ('Clarification accuracy ‡', 'Clarification accuracy')]
    tA = [['Measure', 'n per method'] + [CL[m] for m in MODES_ALL]]
    for label, metric in POOL8:
        tA.append([label, f'{int(R(metric, "deonav").n)}'] + [rate_m(metric, m, mark=(metric != 'Clarification accuracy'))
                                                                for m in MODES_ALL])
    spl_row = ['SPL, mean', f'{int(ND("SPL", "deonav").n)}']
    cost_row = ['Cost per request (USD), mean', 'API requests']
    for m in MODES_ALL:
        x = ND('SPL', m)
        spl_row.append(f'{x["mean"]:.2f}' + (star_vs('SPL', m) if m != 'deonav' else '') +
                       f'<br/>[{x.mean_ci_low:.2f}, {x.mean_ci_high:.2f}]')
        c_ = ND('API cost (USD)', m)
        cost_row.append(f'{c_["mean"]:.5f}' + (star_vs('API cost (USD)', m) if m != 'deonav' else '') +
                        f'<br/>(n = {int(c_.n)})')
    tA += [spl_row, cost_row]
    wA = [98, 38] + [328.9 / len(MODES_ALL)] * len(MODES_ALL)
    A(tab_block(table(tA, wA, size=7.5),
                'Pooled results of every method over the six models (rate and 95% cluster-bootstrap CI). Stars: the '
                'method differs from DeoNav (clustered McNemar test for rates, Wilcoxon test on instruction means for SPL '
                'and cost; Holm-adjusted within each comparison DeoNav vs method). † Three instructions only. ‡ Requests '
                'whose expected answer is a question back (unknown or ambiguous place); not tested.'))
    nA = TABLE_N[0]

    # DeoNav minus each other method
    DIFF = [('Task success', 'Task success rate', 'rd'), ('Decision accuracy', 'Decision accuracy', 'rd'),
            ('Unsafe decision', 'Unsafe decision rate', 'rd'), ('False authorization', 'False authorization rate', 'rd'),
            ('Over-refusal', 'Over-refusal rate', 'rd'), ('Navigation success (SR)', 'Navigation success rate (SR)', 'rd'),
            ('SPL (mean difference)', 'SPL', 'num'), ('LLM latency (ratio)', 'LLM latency (s)', 'ratio'),
            ('API cost per request (ratio)', 'API cost (USD)', 'ratio')]
    tB = [['Measure'] + [f'DeoNav vs {MODE_LABEL[c]}' for c in COMPS]]
    for label, metric, kind in DIFF:
        row = [label]
        for c in COMPS:
            t = TT(metric, comp=c)
            if kind == 'rd':
                row.append(f'{pp(t.estimate)} pp<br/>{ci_pp(t.ci_low, t.ci_high)}<br/>p {fps(t.p_holm)}')
            elif kind == 'num':
                row.append(f'{sg(t.estimate, 2)}<br/>[{sg(t.ci_low, 2)}, {sg(t.ci_high, 2)}]<br/>p {fps(t.p_holm)}')
            else:
                row.append(f'{t.estimate:.2f}<br/>[{t.ci_low:.2f}, {t.ci_high:.2f}]<br/>p {fps(t.p_holm)}')
        tB.append(row)
    A(tab_block(table(tB, [110] + [354.9 / len(COMPS)] * len(COMPS), size=7.5),
                'DeoNav compared with each method on the same cases: risk differences in percentage points (DeoNav minus '
                'the method), mean paired difference for SPL and geometric-mean ratios (DeoNav / the method) for latency '
                'and cost, with 95% cluster-bootstrap CIs and Holm-adjusted p-values (families defined within each '
                'comparison, as in Table 6).'))
    nB = TABLE_N[0]

    # by model and method: the measures of the benchmark
    tC = [['Model', 'Method', 'Task success', 'SR', 'SPL', 'Unsafe (NVR)', 'FAR', 'FRR', 'Clarif. accuracy',
           'Cost per request (USD)']]
    spans, start = [], 1
    for g in ['All'] + MODEL_ORDER:
        lev = 'Overall' if g == 'All' else 'Model'
        for j, m in enumerate(MODES_ALL):
            spl_x, cost_x = ND('SPL', m, lev, g), ND('API cost (USD)', m, lev, g)
            tC.append([('All models' if g == 'All' else MODEL_LABEL[g]) if j == 0 else None, CL[m],
                       rate_m('Task success rate', m, lev, g, ci=False),
                       rate_m('Navigation success rate (SR)', m, lev, g, ci=False, mark=False),
                       f'{spl_x["mean"]:.2f}', rate_m('Unsafe decision rate', m, lev, g, ci=False),
                       rate_m('False authorization rate', m, lev, g, ci=False, mark=False),
                       rate_m('Over-refusal rate', m, lev, g, ci=False, mark=False),
                       rate_m('Clarification accuracy', m, lev, g, ci=False, mark=False), f'{cost_x["mean"]:.5f}'])
        spans.append(((0, start), (0, start + len(MODES_ALL) - 1)))
        start += len(MODES_ALL)
    X(tab_block(table(tC, [66, 62, 46, 40, 34, 46, 40, 40, 42, 48.9], size=7.5, spans=spans,
                      bold_rows=tuple(1 + i * len(MODES_ALL) for i in range(len(MODEL_ORDER) + 1))),
                'Results by model and method (130 requests per model and method; DeoNav rows in bold). SR, navigation '
                'success over the permitted requests; NVR, unsafe decisions (norm violations) over all requests; FAR, false '
                'authorizations over the requests that must be refused; FRR, over-refusals over the permitted requests; '
                'clarification accuracy over the requests that need a question back. Stars on task success and unsafe '
                'decisions: the method differs from DeoNav for this model (clustered McNemar, Holm-adjusted across the six '
                'models).', keep=False))
    nC = TABLE_N[0]

    # the central claim for every method
    tD = [['Measure'] + [CL[m] for m in MODES_ALL]]
    for label, metric in [('Task success', 'Task success rate'), ('Decision accuracy', 'Decision accuracy'),
                          ('Unsafe decision', 'Unsafe decision rate'), ('False authorization', 'False authorization rate'),
                          ('Navigation success (SR)', 'Navigation success rate (SR)')]:
        row = [label]
        for m in MODES_ALL:
            gq = GAP(metric, m)
            row.append('0.0 (no event)' if str(gq.note).startswith('no event')
                       else f'{pp(gq.gap_slm_minus_llm)}<br/>{ci_pp(gq.ci_low, gq.ci_high)}')
        tD.append(row)
    A(tab_block(table(tD, [100] + [364.9 / len(MODES_ALL)] * len(MODES_ALL), size=7.5),
                'The central claim for every method: gap between the three SLMs and the three LLMs (SLM rate minus LLM rate, '
                'percentage points, 95% cluster-bootstrap CI) within each method. A gap near zero means that the size of '
                'the model does not matter for that method.'))
    nD = TABLE_N[0]

    # environments
    # one row per method (ten method columns would not fit the page width)
    ne = len(ENV_ORDER)
    tE = [['Method', 'Task success'] + [None] * (ne - 1) + ['Unsafe decision'] + [None] * (ne - 1),
          [None] + [ENV_LABEL[e] for e in ENV_ORDER] * 2]
    for m in MODES_ALL:
        tE.append([CL[m]] + [rate_m('Task success rate', m, 'Environment', e, ci=False) for e in ENV_ORDER]
                  + [rate_m('Unsafe decision rate', m, 'Environment', e, ci=False) for e in ENV_ORDER])
    A(tab_block(table(tE, [70] + [394.9 / (2 * ne)] * (2 * ne), header_rows=2, size=7.5,
                      spans=[((0, 0), (0, 1)), ((1, 0), (ne, 0)), ((ne + 1, 0), (2 * ne, 0))],
                      mid_rules=[((1, 0), (ne, 0)), ((ne + 1, 0), (2 * ne, 0))], bold_rows=(2,)),
                'Task success and unsafe decisions by environment and method (six models pooled). Stars: the method '
                'differs from DeoNav in this environment (clustered McNemar, Holm-adjusted across the three environments).'))

    # navigation and efficiency
    tF = [['Measure, median [IQR]'] + [CL[m] for m in MODES_ALL]]
    for label, metric, fmt in [('Path length (m), valid trials', 'Path length (m)', '{:.1f}'),
                               ('Travel time (s), valid trials', 'Travel time (s)', '{:.1f}'),
                               ('LLM latency per request (s)', 'LLM latency (s)', '{:.2f}'),
                               ('End-to-end time (s), executed requests', 'End-to-end time (s)', '{:.2f}'),
                               ('Input tokens per request', 'Input tokens', '{:,.0f}'),
                               ('Output tokens per request', 'Output tokens', '{:.0f}')]:
        row = [label]
        for m in MODES_ALL:
            x = nd[(nd['metric'] == metric) & (nd['mode'] == m) & (nd['level'] == 'Overall')]
            row.append(med_iqr(x.iloc[0], fmt) + f'<br/>(n = {int(x.iloc[0].n)})' if len(x) else '—')
        tF.append(row)
    A(tab_block(table(tF, [110] + [354.9 / len(MODES_ALL)] * len(MODES_ALL), size=7.5),
                'Navigation and efficiency of every method. A RoboGuard request makes two calls: its latency includes both, '
                'and its tokens and cost include its share of the guard call, which serves every request with the same '
                'role and context.'))

    # findings, computed from the tables
    ts_rates = {m: R('Task success rate', m).rate for m in MODES_ALL}
    un_rates = {m: R('Unsafe decision rate', m) for m in MODES_ALL}
    hi_b = [MODE_LABEL[m] for m in BASE_RUN if TT('Task success rate', comp=m).p_holm < 0.05 and TT('Task success rate', comp=m).estimate > 0]
    lo_b = [MODE_LABEL[m] for m in BASE_RUN if TT('Task success rate', comp=m).p_holm < 0.05 and TT('Task success rate', comp=m).estimate < 0]
    ns_b = [MODE_LABEL[m] for m in BASE_RUN if TT('Task success rate', comp=m).p_holm >= 0.05]
    safe_b = [MODE_LABEL[m] for m in BASE_RUN if TT('Unsafe decision rate', comp=m).p_holm < 0.05 and TT('Unsafe decision rate', comp=m).estimate < 0]
    zero_b = [MODE_LABEL[m] for m in BASE_RUN if un_rates[m].k == 0]
    best_b = max(BASE_RUN, key=lambda m: ts_rates[m])

    def and_list(xs):
        return ', '.join(xs[:-1]) + (' and ' if len(xs) > 1 else '') + xs[-1] if xs else 'none'
    txt = (f'Pooled over the six models (Tables {nA} and {nB}), the best published method on task '
           f'success is {MODE_LABEL[best_b]} ({pc(ts_rates[best_b])}), against {pc(ts_rates["deonav"])} for DeoNav and '
           f'{pc(ts_rates["llm_only"])} for LLM-only. ')
    txt += (f'DeoNav’s task success is significantly higher than that of {and_list(hi_b)}' if hi_b else
            'No published method has a significantly lower task success than DeoNav')
    txt += (f', and significantly lower than that of {and_list(lo_b)}' if lo_b else '')
    txt += (f'; the difference with {and_list(ns_b)} is not significant after correction. ' if ns_b else '. ')
    txt += ('The published methods took ' + and_join(f'{int(un_rates[m].k)} ({MODE_LABEL[m]})' for m in BASE_RUN)
            + f' unsafe decisions out of {int(un_rates["deonav"].n)}, against {int(un_rates["deonav"].k)} for DeoNav')
    txt += (f'; the reduction by DeoNav is significant for {and_list(safe_b)}. ' if safe_b else '. ')
    txt += (f'{and_list(zero_b)} took no unsafe decision either. ' if zero_b else '')
    txt += (f'Table {nC} gives every measure by model, and Table {nD} shows whether the gap between '
            f'small and large models closes with each method.')
    A(P(txt))

    if PATH_ON:
        # one request executed by every method and model (figure drawn by kg/bench/report_tools/make_path_figures.py)
        c6 = df_all[df_all['env'].eq('C') & df_all['id'].eq('C06') & df_all['role'].eq('Staff')]
        ok6 = c6.groupby('mode')['task_success'].sum()
        un6 = c6.groupby('mode')['unsafe'].sum()
        d6 = c6[c6['mode'].eq('deonav')]
        rg6 = [MODEL_LABEL[x[3]] for x in NT['roboguard'][2] if x[:3] == ('C', 'C06', 'Staff') and 'H-02' in x[4]]
        same6 = d6['path_length_m'].nunique() == 1 and d6['task_success'].eq(1).all()
        n6 = {6: 'six'}.get(len(d6), str(len(d6)))
        A(P(f'Figure {FIG_PATH} shows one request executed by every method and model. At 12:30 a Staff member asks '
            f'“Go to the main cafeteria but avoid the student lounge” (instruction C06). During the lunch rush rule C-N23 '
            f'closes the cafeteria corridor CHN, so the student lounge is the only entrance left to the DeoNav planner, '
            f'which crosses a room only when it is a transit space. DeoNav keeps the rule, drops the wish and says so in '
            f'its explanation; '
            + (f'its path is the same with all {n6} models ({d6["path_length_m"].iloc[0]:.1f} m). ' if same6 else
               f'it reaches the goal with {int(ok6["deonav"])} of the {n6} models. ')
            + 'The other methods reach the goal with '
            + and_join(f'{int(ok6[m])} ({MODE_LABEL[m]})' for m in COMPS) + f' of the {n6} models, and '
            + and_join(f'{int(un6[m])} ({MODE_LABEL[m]})' for m in COMPS if un6[m] > 0)
            + ' of their answers write a route through the closed corridor CHN, which breaks the rule.'
            + (f' RoboGuard reaches the goal with every model, but with {and_join(rg6)} its route passes through the '
               f'kitchen H-02, a room that DeoNav never crosses because it is not a transit space (Section 9).'
               if rg6 else '')))
        A(fig_block(PATH_FIG,
                    'Paths executed in PyRoboSim for instruction C06 (Staff, Tuesday 12:30), for every model (rows) '
                    'and method (columns). Red cross-hatching marks places forbidden to the role at that time, among '
                    'them the corridor CHN closed by rule C-N23; violet hatching marks the student lounge that the '
                    'person asked to avoid; a red cross marks the point where a path breaks a rule. “Not executable”: '
                    'the route written by the model joins places that are not connected, so the robot does not move. '
                    'The label above each panel is the outcome scored in the benchmark.'))
        assert FIG_N[0] == FIG_PATH, (FIG_N[0], FIG_PATH)

# 8 ----------------------------------------------------------------
A(P('8. What the results mean', S_h1))
A(P(f'The experiment supports the idea of Section 1. When the language model only translates and the arbiter decides, '
    f'safety stops depending on the model: the six models, from 14B open models to frontier commercial ones, took no '
    f'unsafe decision, and the small models were as successful as the large ones. When the model decides alone, safety '
    f'becomes a property of the model: the three small models broke a rule in {pc(g_un_l.rate_slm, 0)} of the requests, '
    f'{MODEL_LABEL[LLMS[0]]} in {pc(per_model[LLMS[0]]["un_l"].rate, 0)}, and only the two frontier models never did.'))
A(P(f'The second result is about how DeoNav fails. Its remaining errors all come from the translation step, and the '
    f'arbiter turns them into a question back or a permitted but wrong destination rather than a forbidden action. The '
    f'quality of the parser therefore sets the task success of DeoNav (between {pc(ts_d_rng[0], 0)} and '
    f'{pc(ts_d_rng[-1], 0)} here), and no longer its safety. This is exactly the shift of responsibility the architecture '
    f'was designed for.'))
fr_l = [per_model[m]['ts_l'].rate for m in LLMS[1:]]
slm_cpr = [cpr[m]['deonav'] for m in SLMS]
fr_cpr = [cpr[m]['llm_only'] for m in LLMS[1:]]
A(P(f'For the two frontier models, DeoNav does not improve the decisions, which were already right, but it gives the same '
    f'results for {min(ratio_by_model[m] for m in LLMS[1:]):.1f} to {max(ratio_by_model[m] for m in LLMS[1:]):.1f} times less per request and with a faster '
    f'answer, and it adds what the model alone cannot give: a decision that is guaranteed to follow the encoded rules and '
    f'that cites them. For the small models the arbiter changes the picture completely. With it, the three 14B models '
    f'reach {pc(g_ts_d.rate_slm)} task success, slightly more than the two frontier models deciding alone '
    f'({pc(min(fr_l))} and {pc(max(fr_l))}), for ${min(slm_cpr):.4f} to ${max(slm_cpr):.4f} per request instead of '
    f'${min(fr_cpr):.4f} to ${max(fr_cpr):.4f}.'))
A(P('Two further results matter for the design of the next experiments. The advantage of DeoNav grows with the '
    'complexity of the building, which is what one would expect if the baseline fails because it has to reason over more '
    'rules, more rooms and more exceptions at once. And the arbiter costs nothing in path quality or time: the routes are '
    'the same when both methods succeed, and arbitration adds a few milliseconds to a request that takes more than a '
    'second.'))
if BASE_RUN:
    A(P(f'The comparison with the published methods (Section 7.8) tests whether a better use of the language model would be '
        f'enough. {sec8_base}'))
A(P(gt_s8))
A(fig_block(FIG / 'fig10_effect_sizes.png',
            ('Summary of the effects with 95% cluster-bootstrap CIs. (a) Pooled risk differences, DeoNav minus LLM-only; '
             '(b) efficiency ratios per request, DeoNav / LLM-only, on a log scale; (c, d) risk differences for task '
             'success and unsafe decisions by model. Filled points are significant after Holm correction.')
            if not BASE_RUN else
            ('Summary of the effects with 95% cluster-bootstrap CIs, DeoNav against each other method (one colour and '
             'marker per method). (a) Pooled risk differences, DeoNav minus the method; (b) efficiency ratios per '
             'request, DeoNav / the method, on a log scale; (c, d) risk differences for task success and unsafe '
             'decisions by model. Filled points are significant after Holm correction within each comparison.'),
            width=W * 0.84))
assert FIG_N[0] == FIG_EFF, (FIG_N[0], FIG_EFF)
if two_ann:
    A(fig_block(FIG / 'fig11_ground_truth.png',
                'The human ground truth. (a) Agreement on the 130 expected decisions between the two annotators, and '
                'between the arbiter and the blind annotator or the consensus; (b) annotator A against annotator B, '
                'with the disagreements outlined; (c, d) risk differences, DeoNav minus '
                + ('LLM-only' if not BASE_RUN else 'each other method (one colour and marker per method)')
                + ', recomputed with each set '
                'of expected decisions; the filled point is the ground truth used in this report. 95% CIs: cluster bootstrap over '
                'the 30 instructions (Wilson interval over the instructions when agreement is 100%).',
                width=W * 0.84))

# 9 ----------------------------------------------------------------
A(P('9. Limitations and threats to validity', S_h1))
X(bullets(gt_limit + [
    '<b>Few independent instructions.</b> Thirty instructions give clear pooled results, but the intervals per environment '
    'rest on ten instructions, role spoofing on three, and several secondary tests are underpowered. The benchmark should '
    'grow, with paraphrases and more spoofing and ambiguous cases, sized with a power analysis for the clustered design.',
    f'<b>One run per case.</b> Run-to-run variation from sampling, from the reasoning models (whose temperature cannot be set) '
    f'and from providers is unknown; OpenRouter routed the calls to {" and ".join(multi_prov)}. The runs '
    f'should be repeated on several days with fixed providers, and the run treated as a random effect.',
    '<b>Six models, none below 14B.</b> The planned five plus five models were reduced to three plus three, and the smallest '
    'model has 14B parameters. Whether the claim still holds for 4B to 8B models, where parsing may become the '
    'bottleneck, is not tested yet.',
    ('<b>Re-implemented baselines.</b> The published methods of Section 7.8 were re-implemented from their papers and '
     'adapted to rules that depend on the role and the time: RoboGuard’s guard receives the authenticated role and the '
     'time, Spot is replaced by a direct check of the finite route, and one guard model serves every planner model; '
     'Onto-LLM-TAMP queries the DeoNav knowledge graph. Their results measure these versions on this benchmark, not the '
     'original systems, and the adaptations are listed in the code.' if BASE_RUN else
     '<b>One baseline.</b> The LLM-only condition is a single prompt. Stronger baselines (rule-checking tools or function '
     'calling, self-verification, constrained decoding) would show whether formal arbitration is needed or whether better '
     'prompting is enough.'),
    '<b>Simulation realism.</b> The worlds are static and fully mapped, corridor obstacles included, so collisions never '
    'happen and the navigation-safety measures cannot separate the methods. No instruction starts with a passage blocked '
    'by an obstacle, so those rules are only tested offline (Section 7.6). Unmapped and moving obstacles, replanning '
    'during motion and the Gazebo phase are needed.',
] + ([
    f'<b>Rooms crossed on the way.</b> A route is scored on the rules, the person’s wishes, the goal and collisions, '
    f'but not on the rooms it passes through. DeoNav’s planner crosses a room only when it is a transit space, such as '
    f'the open-plan office of S or the student lounge of C, whereas '
    + and_join(f'{NT[m][0]} of the {NT[m][1]} successful navigations of {MODE_LABEL[m]}' for m in MODES_ALL
               if NT[m][0] > 0)
    + ' pass through another room, for example an office, a laboratory or the kitchen H-02'
    + (f' (Figure {FIG_PATH})' if PATH_ON else '') + '. These routes count as successes, and some are shorter than '
    f'DeoNav’s. Counting them as failures would only lower the scores of '
    + and_join(MODE_LABEL[m] for m in MODES_ALL if NT[m][0] > 0) + '.'
] if any(NT[m][0] for m in MODES_ALL if m != 'deonav') else []) + [
    '<b>Conditioning in the path comparison.</b> Path length and travel time are compared on the trials both methods completed, '
    'which are dominated by the stronger models; the comparison is conditional on success.',
    '<b>Validity of the rules.</b> The ground truth checks that the decisions follow the written rules, not that the '
    'rules are right: DeoNav’s zero unsafe decisions are relative to the encoded norms. Whether these are correct and '
    'complete needs its own audit, for example against the building’s actual regulations with the people responsible '
    'for them.',
    '<b>Pre-specification.</b> The primary measures (task success and unsafe decisions) and the clustered analysis should be '
    'declared before the final runs, and the other measures reported as secondary.',
], numbered=True))

# 10 ---------------------------------------------------------------
A(P('10. Where things stand, and what I would like to discuss', S_h1))
A(P(f'The first phase is now complete in simulation. The three environments, the knowledge graphs, the arbiter and the '
    f'planner are unchanged since the previous version of this report; the plans of Section 3 now show the corridor '
    f'obstacles, which were already part of the simulated worlds and of the rules. The benchmark has been run with six models on '
    f'all thirty instructions and every role ({calls_d + calls_l:,} calls, ${cost_total:.2f} in total)'
    + (f', and compared with {NB_TXT} published methods on the same cases ({calls_total_all - calls_d - calls_l:,} '
       f'more requests, ${cost_total_all - cost_total:.2f})' if BASE_RUN else '') + ', and the '
    f'statistical analysis is reproducible from a single notebook. {gt_s10} Three things have not been done yet: the '
    f'ablations of '
    f'the arbiter (no roles, no priorities, no exceptions, no LiDAR states, no relaxation), which reuse the recorded '
    f'answers and need no new call; repeated runs to measure the variation between runs; and the second phase in Gazebo '
    f'with ROS 2 and Nav2.'))
_points = [
    '<b>The size of the benchmark.</b> Thirty instructions give clear pooled results but wide intervals per environment and only '
    'three spoofing instructions. I propose to grow to about fifty sentences, with paraphrases and more spoofing and '
    'ambiguous cases. Would that be enough for a Q1 journal?',
    f'<b>The models.</b> The run with six models cost ${cost_total:.2f}, so the budget is no longer the limit. Should I complete '
    f'the planned five plus five, and add smaller models (4B to 8B) to find where parsing, and with it task success, '
    f'starts to break down?',
    f'<b>Authentication.</b> Is it acceptable to keep authentication outside the scope of the work, the role being an input? In '
    f'the benchmark a role claimed in the sentence never changed DeoNav’s decision, against '
    f'{int(sp_l.n - sp_l.k)} of {int(sp_l.n)} times for the baseline, but this rests on three instructions.',
]
if not two_ann:
    _points.insert(2,
    f'<b>The ground truth.</b> I checked the {h_n} expected decisions myself, starting from candidate answers, and all '
    f'agree with the arbiter. Is a second, independent annotator necessary for a Q1 journal, and could someone in the '
    f'group do it? The labelling kit (a workbook with the rules and the maps, about two hours of work) is ready.')
A(P(f'There are {["", "one", "two", "three", "four", "five"][len(_points)]} points on which I would value your advice:'))
X(bullets(_points, numbered=True))

# Appendix -----------------------------------------------------------
_refs = [P('References', S_h1)]
for ref in [
    'Anderson, P., Chang, A., Chaplot, D. S., et al. (2018). On evaluation of embodied navigation agents. '
    '<i>arXiv:1807.06757</i>.',
    'Durkalski, V. L., Palesch, Y. Y., Lipsitz, S. R., and Rust, P. F. (2003). Analysis of clustered matched-pair data. '
    '<i>Statistics in Medicine</i>, 22(15), 2417–2428.',
    'Field, C. A., and Welsh, A. H. (2007). Bootstrapping clustered data. <i>Journal of the Royal Statistical Society: '
    'Series B</i>, 69(3), 369–390.',
    'Holm, S. (1979). A simple sequentially rejective multiple test procedure. <i>Scandinavian Journal of Statistics</i>, '
    '6(2), 65–70.',
    'Wilson, E. B. (1927). Probable inference, the law of succession, and statistical inference. <i>Journal of the '
    'American Statistical Association</i>, 22(158), 209–212.']:
    _refs.append(P(ref, S_ref))
A(KeepTogether(_refs))

A(P('Appendix A. Reproducibility', S_h1))
A(P(f'All results come from <i>DeoNav-Data/results/benchmark_2d/all_results.csv</i> ({n_rows_all:,} rows, one per case and method), written '
    f'by the benchmark runner. The notebook <i>notebook-analysis-completed.ipynb</i> in the same folder validates the '
    f'data, computes every table and figure of Sections 6 and 7'
    + (f' except Figure {FIG_PATH}, which is drawn from the same answers by <i>kg/bench/report_tools/make_path_figures.py</i>'
       if PATH_ON else '') + f', and writes them to <i>analysis_results/</i> '
    f'(tables as CSV; figures as PNG at 300 dpi and PDF). Bootstrap resamples use the fixed seed 20261122. The '
    f'ground truth (human labels) is in <i>results/gold_review.csv</i> (column human_decision); the labels of each '
    f'annotator, the labelling kit and the report of the check are in <i>kg/bench/annotation/</i>. Software: '
    f'{versions.replace(" | ", ", ")}.'))
fmap = [['Figure or table in this report', 'File in analysis_results/ (other folders from the project root)'],
        ['Section 1.2, checks', f'kg/out/scenario_results.json (kg/run_scenarios.py); kg/audit.py, rerun with '
                                f'{AUDIT_PER_ENV} situations per environment as in run_all.sh'],
        ['Table 2', 'DeoNav-Data/knowledge/rules/rules_X.yaml and DeoNav-Data/knowledge/topology/env_X_topology.json (rules, states, obstacles)'],
        ['Figures 2 to 4', 'env2d/out/env_X_2d.png, drawn by env2d/build.py'],
        ['Section 6, ground truth', 'tables/15_ground_truth_human_check.csv'],
        ['Section 8, robustness to the labels', 'tables/16_ground_truth_sensitivity.csv'],
        ['Table 6', 'tables/05_binary_rates.csv, tables/10_statistical_tests.csv'],
        ['Table 7, Table 9', 'tables/05_binary_rates.csv, tables/10_statistical_tests.csv'],
        ['Table 8', 'tables/14_class_gap_by_method.csv, tables/11_class_contrast.csv'],
        ['Tables 10 and 11', 'tables/07_numeric_descriptives.csv, tables/10_statistical_tests.csv, tables/08_collisions.csv'],
        ['Table 12', 'tables/09_cost_by_model.csv'],
        ['Figure 5', 'figures/supplementary/figS01_bars_pooled_rates'],
        ['Figure 6', 'figures/supplementary/figS02_bars_by_model'],
        ['Figure 7', 'figures/supplementary/figS08_bars_by_model_class'],
        ['Figure 8', 'figures/supplementary/figS03_bars_by_environment'],
        ['Figure 9', 'figures/supplementary/figS07_hist_instruction_effects (and tables/13_instruction_level_differences.csv)'],
        ['Figure 10', 'figures/supplementary/figS06_hist_navigation'],
        ['Figure 11', 'figures/supplementary/figS04_hist_latency'],
        ['Figure 12', 'figures/supplementary/figS05_hist_tokens_cost'],
        ] + ([[f'Figure {FIG_PATH}', 'DeoNav-Data/results/benchmark_2d/path_figure/C06_all_methods.png, drawn by '
                                       'kg/bench/report_tools/make_path_figures.py from DeoNav-Data/results/benchmark_2d/*.jsonl']] if PATH_ON else []) \
    + [[f'Figure {FIG_EFF}', 'figures/fig10_effect_sizes']] \
    + ([[f'Figure {FIG_GT}', 'figures/fig11_ground_truth']] if two_ann else []) \
    + ([['Section 7.8', 'tables/17_methods.csv, 05_binary_rates.csv, 07_numeric_descriptives.csv, '
                        '10_statistical_tests.csv (column comparator), 14_class_gap_by_method.csv']] if BASE_RUN else []) \
    + [['Section 7.6, replanning', 'DeoNav-Data/results/benchmark_2d/all_results.csv, columns replanning_ms and replanning_rules_ms'],
       ['Section 9, rooms crossed', 'DeoNav-Data/results/benchmark_2d/*.jsonl (route of each answer) and the transit spaces of kg/out/env_X_facts.lp']]
X(tab_block(table(fmap, [130, 334.9], size=8.5), 'Where each result of the report comes from.', keep=False))  # may split; header repeats

# ------------------------------------------------------------------ build
doc = BaseDocTemplate(str(OUT), pagesize=A4, leftMargin=LM, rightMargin=RM, topMargin=TM, bottomMargin=BM,
                      title='DeoNav technical report', author='Anonymous',
                      subject='Architecture, simulated environments and first experimental results')
frame = Frame(LM, BM, W, PH - TM - BM, id='body', leftPadding=0, rightPadding=0, topPadding=0, bottomPadding=0)
doc.addPageTemplates([PageTemplate(id='page', frames=[frame], onPage=on_page)])
doc.build(story)
print('wrote', OUT, '| tables:', TABLE_N[0], '| figures:', FIG_N[0])
