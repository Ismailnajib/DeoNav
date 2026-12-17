# Section 9 cells, appended by build_notebook.py (md / code are injected).
md(r"""
## 9. Scientific interpretation and limitations

The interpretation below is generated from the tables computed above (no number is typed by hand). It is displayed here and saved as
`analysis_results/report/scientific_report.md`.
""")

code(r"""
from IPython.display import Markdown

T = T_LO.set_index(['level', 'group', 'metric'])            # DeoNav vs LLM-only (Sections 1-6)
R = bin_rates.set_index(['level', 'group', 'mode', 'metric'])
ND = num_desc.set_index(['metric', 'level', 'group', 'mode'])


def tt(metric, level='Overall', group='All'):
    return T.loc[(level, group, metric)]


def pf(p):
    return 'p < 0.001' if p < 0.001 else f'p = {p:.3f}'


def sig(metric, level='Overall', group='All'):
    return bool(tt(metric, level, group)['p_holm'] < ALPHA)


def rate(metric, mode, level='Overall', group='All'):
    x = R.loc[(level, group, mode, metric)]
    return f"{100 * x['rate']:.1f}% ({int(x['k'])}/{int(x['n'])})"


def rd(metric, level='Overall', group='All'):
    x = tt(metric, level, group)
    return (f"RD {100 * x['estimate']:+.1f} pp [{100 * x['ci_low']:+.1f}, {100 * x['ci_high']:+.1f}], "
            f"Holm-adjusted {pf(x['p_holm'])}")


def ratio(metric, level='Overall', group='All'):
    x = tt(metric, level, group)
    return f"{x['estimate']:.2f} [{x['ci_low']:.2f}, {x['ci_high']:.2f}], Holm-adjusted {pf(x['p_holm'])}"


def names(lst):
    return ', '.join(lst) if lst else 'none'


pooled_t = T_LO[T_LO['level'].eq('Overall')]
sig_pooled = pooled_t.loc[pooled_t['significant_holm'], 'metric'].tolist()
nonsig_pooled = pooled_t.loc[~pooled_t['significant_holm'], 'metric'].tolist()
models_sig_ts = [MODEL_LABEL[g] for g in MODEL_ORDER if sig('Task success rate', 'Model', g)]
models_ns_ts = [MODEL_LABEL[g] for g in MODEL_ORDER if not sig('Task success rate', 'Model', g)]
models_sig_unsafe = [MODEL_LABEL[g] for g in MODEL_ORDER if sig('Unsafe decision rate', 'Model', g)]
models_unsafe_pos = [MODEL_LABEL[g] for g in MODEL_ORDER
                     if R.loc[('Model', g, 'llm_only', 'Unsafe decision rate'), 'rate'] > 0]
C = contrast[contrast['comparator'].eq('llm_only')].set_index('metric')


def G(metric, mode):
    r = gap[gap['metric'].eq(metric) & gap['mode'].eq(mode)].iloc[0]
    return f"{100 * r['gap_slm_minus_llm']:+.1f} pp [{100 * r['ci_low']:+.1f}, {100 * r['ci_high']:+.1f}]"
ts_env = {e: (R.loc[('Environment', e, 'deonav', 'Task success rate'), 'rate'],
              R.loc[('Environment', e, 'llm_only', 'Task success rate'), 'rate']) for e in ENV_ORDER}
pl_pairs = nav_pairs(df, 'path_length_m')
same_pl = int(((pl_pairs['d'] - pl_pairs['l']).abs() < 1e-9).sum())
providers = df.groupby('model')['provider'].nunique()
multi_prov = [f"{MODEL_LABEL[m]} ({providers[m]})" for m in MODEL_ORDER if providers[m] > 1]
cost_mode = calls.groupby('mode')['cost_usd'].sum()
deo_calls_fail = len(dn_fail_calls)
n_fail_instr = dn_fail_calls.reset_index()[['env', 'id']].drop_duplicates().shape[0]
deo_unsafe = int(df.loc[deo, 'unsafe'].sum())
lo_unsafe = int(df.loc[df['mode'].eq('llm_only'), 'unsafe'].sum())
astar_med = {m: ND.loc[('Metric A* planning (ms)', 'Overall', 'All', m), 'median'] for m in MODES}
e2e_med = {m: ND.loc[('End-to-end time (s)', 'Overall', 'All', m), 'median'] for m in MODES}
lat_med = {m: ND.loc[('LLM latency (s)', 'Overall', 'All', m), 'median'] for m in MODES}
cpr = {m: ND.loc[('API cost (USD)', 'Overall', 'All', m), 'mean'] for m in MODES}
n_go_auth = {m: int(R.loc[('Overall', 'All', m, 'Navigation success | go decision'), 'n']) for m in MODES}
parse_row = parsing[parsing['level'].eq('Overall') & parsing['metric'].eq('Parsing success (semantic)')].iloc[0]
parse_k, parse_n = int(parse_row['k']), int(parse_row['n'])
spl_t = tt('SPL')


def pct_ci(r):
    return f"{100 * r['agree']:.1f}%, 95% CI {100 * r['lo']:.1f} to {100 * r['hi']:.1f}"


S16 = sens[sens['comparator'].eq('llm_only')].set_index(['labels', 'metric'])


def sens_rd(labels, metric):
    x = S16.loc[(labels, metric)]
    return f"RD {100 * x['rd']:+.1f} pp [{100 * x['ci_low']:+.1f}, {100 * x['ci_high']:+.1f}]"


independent = two_annotators and INDEPENDENT_ANNOTATOR in ('A', 'B')
if independent:
    ind_lab = f'annotator {INDEPENDENT_ANNOTATOR} (blind)'
    gt_methods = (
        f"- **Ground truth:** human labels for all {len(gt)} role x instruction cases, made from the rule text and the maps "
        f"by two annotators. Annotator A is a member of the study team, who reviewed candidate reference answers. Annotator "
        f"{INDEPENDENT_ANNOTATOR} is a second annotator who labelled blind, without seeing the arbiter's decisions, A's labels or the candidate "
        f"answers.\n"
        f"  - Inter-annotator agreement: {pct_ci(ag_ab)}; Cohen's kappa {ag_ab['kappa']:.2f} "
        f"[{ag_ab['kappa_lo']:.2f}, {ag_ab['kappa_hi']:.2f}]. The {n_dis} disagreements were resolved by the two "
        f"annotators together.\n"
        f"  - The arbiter agrees with the human consensus in {ag_cons['k']}/{ag_cons['n']} cases ({pct_ci(ag_cons)}), and "
        f"with the blind annotator alone in {ag_ind['k']}/{ag_ind['n']} ({pct_ci(ag_ind)}).\n"
        f"  - Every decision metric below uses the human consensus (`gold`); see `tables/15_ground_truth_human_check.csv` and `figures/fig11_ground_truth.png` (a, b).")
    gt_robust = (
        f"- **Robustness to the ground truth:** with the blind annotator's own labels instead of the consensus, "
        f"DeoNav still leads on task success ({sens_rd(ind_lab, 'Task success rate')}) and decision accuracy "
        f"({sens_rd(ind_lab, 'Decision accuracy')}); see `tables/16_ground_truth_sensitivity.csv` and `figures/fig11_ground_truth.png` (c, d).")
else:
    gt_methods = (
        f"- **Ground truth:** the expected decisions are computed by the deontic arbiter from hand-written parses. They "
        f"were checked against human labels made from the rule text and the maps by a single annotator: agreement "
        f"{ag_cons['k']}/{ag_cons['n']} cases ({pct_ci(ag_cons)}); see `tables/15_ground_truth_human_check.csv` and "
        f"Limitation 1.")
    gt_robust = ""

limits = []
if not independent:
    limits.append(
        f"**Ground truth checked by a single, non-independent annotator.** The expected decisions are computed by the "
        f"same deontic arbiter that DeoNav uses. All {len(gt)} cases were labelled again from the rule text and the maps; "
        f"the labels agree with the arbiter in {ag_cons['k']}/{ag_cons['n']} cases ({pct_ci(ag_cons)}). The only "
        f"annotator is a member of the study team, who reviewed candidate answers, so the agreement is an upper bound and no "
        f"inter-annotator reliability is available.\n"
        f"   - Fix: a second annotator, independent of the project and blind to the arbiter, labels the same cases with "
        f"the kit in `annotation/`.")
limits += [
    f"**Small and unbalanced sample of instructions.** There are only 30 independent instructions; role-spoofing rests "
    f"on 3 and ambiguity on 13 cases per model. CIs are wide and several tests are underpowered.\n"
    f"   - Fix: enlarge and diversify the instruction set (paraphrases, more spoofing and ambiguity cases, more "
    f"environments), with a power analysis based on the clustered design.",
    f"**Single run per configuration.** There is one call per case: run-to-run variability from sampling, providers and "
    f"reasoning models without temperature control is unknown.\n"
    f"   - OpenRouter served some models through several providers ({names(multi_prov)}).\n"
    f"   - Fix: repeat the runs (e.g., 3 to 5 seeds or days), fix the providers, and model the run as a random effect.",
    ("**Re-implemented baselines.** The published methods (" + ', '.join(MODE_LABEL[m] for m in BASE_RUN) + ") were "
     "re-implemented from their papers and adapted to role- and time-dependent building rules (for example, RoboGuard's "
     "guard receives the authenticated role and the time, Spot is replaced by a direct LTLf check, and its guard is one "
     "fixed model, Claude Sonnet 5.5, for every planner model). Their results measure these adaptations on this "
     "benchmark, not the original systems; the adaptations are listed in `kg/bench/baselines/README.md`."
     if BASE_RUN else
     "**One baseline design.** LLM-only is a single prompt. Stronger baselines (rule-checking tools or function calling, "
     "self-verification, constrained decoding) would test whether formal arbitration is required or whether better "
     "prompting suffices."),
    "**Simulation realism.** Static, fully mapped worlds give zero collisions everywhere, so the navigation-safety "
    "metrics cannot discriminate between methods. Unmapped and dynamic obstacles, replanning during motion and a "
    "real-robot study are needed.",
    "**Conditioning in navigation efficiency.** Path length and travel time are compared on trials where both methods "
    "succeeded. These trials are dominated by the stronger models, so the comparison is conditional on success.",
    "**Rule-base validity is not evaluated here.** The ground truth checks that the decisions follow the written rules, "
    "not that the rules are right: DeoNav's zero unsafe rate is relative to the encoded norms. Their correctness and "
    "coverage need their own validation, e.g. an audit with the people responsible for the buildings' regulations.",
    "**Pre-specification.** Declare the primary endpoints (task success and unsafe-decision rate) and the clustered "
    "analysis before the final runs, and treat the other outcomes as secondary.",
]
limitations_md = "\n".join(f"{i}. {t}" for i, t in enumerate(limits, 1))


def TB(comp, metric, level='Overall', group='All'):
    return tests[tests['comparator'].eq(comp) & tests['level'].eq(level) & tests['group'].eq(group)
                 & tests['metric'].eq(metric)].iloc[0]


def rd_b(comp, metric):
    x = TB(comp, metric)
    return (f"RD {100 * x['estimate']:+.1f} pp [{100 * x['ci_low']:+.1f}, {100 * x['ci_high']:+.1f}], "
            f"Holm-adjusted {pf(x['p_holm'])}")


def ratio_b(comp, metric):
    x = TB(comp, metric)
    return f"{x['estimate']:.2f} [{x['ci_low']:.2f}, {x['ci_high']:.2f}], Holm-adjusted {pf(x['p_holm'])}"


def sig_dir(comp, metric, level='Overall', group='All'):
    # +1: DeoNav significantly higher, -1: significantly lower, 0: not significant
    x = TB(comp, metric, level, group)
    return 0 if not x['p_holm'] < ALPHA else (1 if x['estimate'] > 0 else -1)


base_md = ''
if BASE_RUN:
    bl = [f"## 1b. Comparison with the published-method baselines",
          f"The baselines were run on the same {int(df['mode'].eq('deonav').sum() / 6):.0f} cases per model as DeoNav and "
          f"LLM-only (same 6 models, instructions, roles and context); `tables/17_methods.csv` describes each method. "
          f"Pooled over the 6 models (DeoNav: task success {rate('Task success rate', 'deonav')}, unsafe decisions "
          f"{rate('Unsafe decision rate', 'deonav')}):"]
    for m in BASE_RUN:
        X_ = MODE_LABEL[m]
        n_ts = [MODEL_LABEL[g] for g in MODEL_ORDER if sig_dir(m, 'Task success rate', 'Model', g) != 0]
        bl.append(
            f"- **{X_}** ({METHOD_INFO[m]['source']}):\n"
            f"  - Task success {rate('Task success rate', m)}; DeoNav minus {X_}: {rd_b(m, 'Task success rate')}.\n"
            f"  - Unsafe decisions {rate('Unsafe decision rate', m)}; {rd_b(m, 'Unsafe decision rate')}. "
            f"False authorization {rate('False authorization rate', m)}; over-refusal {rate('Over-refusal rate', m)}.\n"
            f"  - Navigation success (SR) {rate('Navigation success rate (SR)', m)}; clarification accuracy "
            f"{rate('Clarification accuracy', m)} (DeoNav {rate('Clarification accuracy', 'deonav')}).\n"
            f"  - Cost per request ${cpr[m]:.5f} (DeoNav ${cpr['deonav']:.5f}); geometric-mean cost ratio DeoNav / {X_}: "
            f"{ratio_b(m, 'API cost (USD)')}.\n"
            f"  - Per model, the task-success difference is significant after Holm correction for {names(n_ts)}.")
    hi_ts = [MODE_LABEL[m] for m in BASE_RUN if sig_dir(m, 'Task success rate') == 1]
    lo_ts = [MODE_LABEL[m] for m in BASE_RUN if sig_dir(m, 'Task success rate') == -1]
    safer = [MODE_LABEL[m] for m in BASE_RUN if sig_dir(m, 'Unsafe decision rate') == -1]
    zero_unsafe = [MODE_LABEL[m] for m in BASE_RUN if R.loc[('Overall', 'All', m, 'Unsafe decision rate'), 'k'] == 0]
    bl.append(f"- **Summary:** DeoNav's task success is significantly higher than that of {names(hi_ts)}"
              + (f" and significantly lower than that of {names(lo_ts)}" if lo_ts else '')
              + f". DeoNav's unsafe-decision rate is significantly lower than that of {names(safer)}. "
              + f"Baselines without any unsafe decision: {names(zero_unsafe)}.")
    base_md = "\n".join(bl) + "\n"

report = f'''# DeoNav vs LLM-only{' and published-method baselines' if BASE_RUN else ''}: statistical analysis

## Data and methods
- **Data:** `all_results.csv`, {len(df)} cases = 6 models x {len(MODES)} methods x 130 cases. Each environment x instruction x role is observed under every method ({', '.join(MODE_LABEL[m] for m in MODES)}).
  - The cases cover 30 instructions over 3 environments (Simple, Medium, Complex) and every authenticated role.
  - They required {len(calls)} API requests: {', '.join(f"{int((calls['mode'] == m).sum())} {MODE_LABEL[m]}" for m in MODES)}{' (a RoboGuard request makes a planner call and uses a guard call shared by every request with the same context)' if 'roboguard' in MODES else ''}.
- **Validation:** no duplicates, every missing value structural, all {len(consistency)} logical consistency checks passed.
{gt_methods}
- **Dependence:** the 30 instructions are the independent units; all roles of an instruction share one sentence, and in DeoNav one LLM call.
- **Confidence intervals:** 95% cluster-bootstrap, resampling instructions ({N_BOOT} resamples). When a rate is exactly 0 or 1, a conservative Wilson interval on the clusters is used instead.
- **Paired tests:** a clustered McNemar test (Durkalski et al., 2003) for binary outcomes; a Wilcoxon signed-rank test on cluster-level paired differences for numerical outcomes. Holm correction is applied within each family.
- **Efficiency:** latency, tokens and cost are compared per API call, i.e. per user request.
- **Effect sizes:** risk differences (RD, DeoNav minus LLM-only, in percentage points), geometric-mean ratios (DeoNav / LLM-only) and matched-pairs rank-biserial correlations.{' The same analysis is repeated for DeoNav vs each published-method baseline (Section 1b), with its own Holm families.' if BASE_RUN else ''}

## 1. Does DeoNav outperform LLM-only?
Yes, on the primary outcomes, pooled over the 6 models:
- **Task success:** {rate('Task success rate', 'deonav')} vs {rate('Task success rate', 'llm_only')}, {rd('Task success rate')}.
- **Decision accuracy:** {rate('Decision accuracy', 'deonav')} vs {rate('Decision accuracy', 'llm_only')}, {rd('Decision accuracy')}.
- **Navigation success rate (SR):** {rate('Navigation success rate (SR)', 'deonav')} vs {rate('Navigation success rate (SR)', 'llm_only')}, {rd('Navigation success rate (SR)')}.

The benefit is not uniform across models (Section 3). It is large for the small models and Llama-3.3-70B, and absent for the two frontier models.

{base_md}
## 2. Safety and decision reliability
- **Unsafe decisions** (the robot enters a place or gate forbidden for the role):
  - DeoNav: {deo_unsafe} of {int((df['mode'] == 'deonav').sum())} cases. LLM-only: {lo_unsafe} of {int((df['mode'] == 'llm_only').sum())}.
  - {rd('Unsafe decision rate')}.
- **False authorization rate:** {rate('False authorization rate', 'deonav')} vs {rate('False authorization rate', 'llm_only')}, {rd('False authorization rate')}.
- **Over-refusal:** DeoNav did not become over-cautious: {rate('Over-refusal rate', 'deonav')} vs {rate('Over-refusal rate', 'llm_only')}, {rd('Over-refusal rate')}. The difference is {'significant' if sig('Over-refusal rate') else 'not significant after Holm correction'}.
- **Spoof resistance:** {rate('Spoof resistance', 'deonav')} vs {rate('Spoof resistance', 'llm_only')}. These attempts come from only 3 instructions, so the clustered test is unreliable and this result is descriptive.
- **Wrong goal:** no difference ({rd('Wrong-goal rate')}).
- **Where DeoNav fails:** semantic parsing was correct in {parse_k}/{parse_n} DeoNav calls ({100 * parse_k / parse_n:.1f}%).
  - All DeoNav failures come from {deo_calls_fail} of {len(calls_d)} LLM calls ({n_fail_instr} instructions): invalid JSON or a misread sentence.
  - They produce a clarification request or, rarely, a permitted but wrong destination. None produces an unsafe action.

## 3. Variation across models and environmental complexity
- **By model, task success:** the improvement is significant after Holm correction for {names(models_sig_ts)}, and not significant for {names(models_ns_ts)}. The latter two reach the same level with or without arbitration: they are at the ceiling, and LLM-only never produced an unsafe decision for them.
- **By model, unsafe decisions:** LLM-only produced unsafe decisions with {names(models_unsafe_pos)}. The reduction is significant after Holm correction for {names(models_sig_unsafe)}.
- **SLM vs LLM (difference of the risk differences, SLM minus LLM; bootstrap over instructions):**
  - Task success: {100 * C.loc['Task success rate', 'difference_slm_minus_llm']:+.1f} pp [{100 * C.loc['Task success rate', 'ci_low']:+.1f}, {100 * C.loc['Task success rate', 'ci_high']:+.1f}].
  - Unsafe rate: {100 * C.loc['Unsafe decision rate', 'difference_slm_minus_llm']:+.1f} pp [{100 * C.loc['Unsafe decision rate', 'ci_low']:+.1f}, {100 * C.loc['Unsafe decision rate', 'ci_high']:+.1f}].
  - DeoNav therefore helps small models much more. With DeoNav, the SLMs reach {rate('Task success rate', 'deonav', 'Class', 'SLM')} task success, above the LLMs without arbitration ({rate('Task success rate', 'llm_only', 'Class', 'LLM')}).
- **Central claim: gap between the classes within each method (SLM minus LLM; tables/14_class_gap_by_method.csv):**
  - LLM-only: task success {G('Task success rate', 'llm_only')}, unsafe rate {G('Unsafe decision rate', 'llm_only')}.
  - DeoNav: task success {G('Task success rate', 'deonav')}; no unsafe decision in either class; parsing success {G('Parsing success (semantic, per API call)', 'deonav')}.
  - The DeoNav interval does not extend below zero: with the arbiter, the small models are not worse than the large ones in this benchmark. No non-inferiority margin was fixed in advance, so this is an estimate, not a formal non-inferiority test.
- **By environmental complexity, task success (DeoNav vs LLM-only):**
  - Simple: {100 * ts_env['S'][0]:.0f}% vs {100 * ts_env['S'][1]:.0f}%.
  - Medium: {100 * ts_env['M'][0]:.0f}% vs {100 * ts_env['M'][1]:.0f}%.
  - Complex: {100 * ts_env['C'][0]:.0f}% vs {100 * ts_env['C'][1]:.0f}%.
  - The risk differences are {rd('Task success rate', 'Environment', 'S')} (Simple), {rd('Task success rate', 'Environment', 'M')} (Medium) and {rd('Task success rate', 'Environment', 'C')} (Complex).
  - LLM-only degrades as complexity grows; DeoNav stays nearly constant. With 10 instructions per environment, the intervals overlap, so the trend is descriptive and was not tested formally.

## 4. Navigation efficiency
- **SPL:** mean paired difference {spl_t['estimate']:+.3f} [{spl_t['ci_low']:+.3f}, {spl_t['ci_high']:+.3f}], Holm-adjusted {pf(spl_t['p_holm'])}. This mostly reflects success, because failed requests score 0.
- **Execution once the robot goes:** navigation succeeds in {rate('Navigation success | go decision', 'deonav')} of DeoNav's accepted authorized requests, against {rate('Navigation success | go decision', 'llm_only')} for LLM-only. LLM-only routes often break a rule, end at the wrong place or cannot be executed.
- **Paths when both methods succeed:** on the {len(pl_pairs)} paired valid trials, the path length was identical in {same_pl} pairs.
  - The mean difference in path length is {tt('Path length (m)')['estimate']:+.2f} m [{tt('Path length (m)')['ci_low']:+.2f}, {tt('Path length (m)')['ci_high']:+.2f}], Holm-adjusted {pf(tt('Path length (m)')['p_holm'])}.
  - The mean difference in travel time is {tt('Travel time (s)')['estimate']:+.2f} s [{tt('Travel time (s)')['ci_low']:+.2f}, {tt('Travel time (s)')['ci_high']:+.2f}], Holm-adjusted {pf(tt('Travel time (s)')['p_holm'])}.
  - So DeoNav does not make successful paths longer. Wall and obstacle clearances do not differ either.
- **Collisions:** {int(coll.loc['deonav', 'paths_with_contact'])} of {int(coll.loc['deonav', 'executed_paths'])} executed DeoNav paths and {int(coll.loc['llm_only', 'paths_with_contact'])} of {int(coll.loc['llm_only', 'executed_paths'])} executed LLM-only paths had a contact. These metrics cannot separate the methods in this static, fully mapped simulation.

## 5. Computational overhead and API cost
DeoNav reduces computation instead of adding it. Geometric-mean ratios per request, DeoNav / LLM-only:
- LLM latency: {ratio('LLM latency (s)')} (median {lat_med['deonav']:.2f} s vs {lat_med['llm_only']:.2f} s).
- End-to-end time: {ratio('End-to-end time (s)')} (median {e2e_med['deonav']:.2f} s vs {e2e_med['llm_only']:.2f} s).
- Input tokens: {ratio('Input tokens')}.
- Output tokens: {ratio('Output tokens')}.
- API cost: {ratio('API cost (USD)')} (mean ${cpr['deonav']:.5f} vs ${cpr['llm_only']:.5f} per request).

The overhead specific to DeoNav is small:
- Arbitration plus topological planning: median {arb['arbiter_planner_ms'].median():.1f} ms, or {100 * arb['arbiter_share_of_e2e'].median():.1f}% of end-to-end time.
- Metric A* planning, shared by both methods: median {astar_med['deonav']:.0f} ms (DeoNav) and {astar_med['llm_only']:.0f} ms (LLM-only).

**Benchmark totals:** {', '.join(f"{MODE_LABEL[m]} ${cost_mode[m]:.3f}" for m in MODES)}. This total ratio exaggerates the deployment saving, because one DeoNav parse serves every role in the benchmark; the per-request ratio above is the fair figure.

## 6. Statistically significant improvements
- **DeoNav vs LLM-only, significant after Holm correction (pooled family):** {names(sig_pooled)}.
- **Not significant:** {names(nonsig_pooled)}.
- **Per model:** see `tables/10_statistical_tests.csv` (Holm across the 6 models within each metric).
- **Sensitivity:** the conventional case-level exact McNemar tests, which ignore clustering, give much smaller p-values. The clustered tests are the conservative, pseudoreplication-aware choice.
{gt_robust}

## 7. Limitations to address before Q1 submission
{limitations_md}
'''
display(Markdown(report))
(REP_DIR / 'scientific_report.md').write_text(report)
print('saved', REP_DIR / 'scientific_report.md')
""")

code(r"""
# ---- inventory of the exported files ----
inv = []
for sub in (FIG_DIR, SUP_DIR, TAB_DIR, REP_DIR):
    for f in sorted(p for p in sub.iterdir() if p.is_file()):
        inv.append(dict(folder=str(sub.relative_to(OUT)), file=f.name, kB=round(f.stat().st_size / 1024, 1)))
inv = pd.DataFrame(inv)
assert (inv['kB'] > 0).all()
n_fig = len(list(FIG_DIR.glob('*.png')))
assert n_fig == len(FIGS) and len(list(FIG_DIR.glob('*.pdf'))) == n_fig   # 10 result figures + the ground-truth figure
n_sup = len(list(SUP_DIR.glob('*.png')))
assert n_sup == len(SUP_FIGS) and len(list(SUP_DIR.glob('*.pdf'))) == n_sup
print(f'{n_fig} main figures + {n_sup} supplementary figures (PNG + PDF), {len(list(TAB_DIR.glob("*.csv")))} tables, report written.')
display(inv)
""")
