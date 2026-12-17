# Section 8.1 - supplementary comparison figures (grouped bars + distribution histograms).
# Exec'd by build_notebook.py with md() and code() in scope.

md(r"""
### 8.1 Supplementary figures: grouped bars and histograms of every method

These figures are saved in `analysis_results/figures/supplementary/` (PNG 300 dpi + PDF). The 10 main figures above are unchanged.

- **Grouped bar charts (S1-S3, S8)**: the rate of each method side by side, with 95% cluster-bootstrap CIs. Stars give the Holm-adjusted
  p-value of the clustered McNemar test (\* < 0.05, \*\* < 0.01, \*\*\* < 0.001, ns = not significant). With two methods the stars sit
  above the pair; with more methods they sit above each other method's bar and test DeoNav against that method (no mark = not
  significant). A short coloured stub on the baseline marks a rate of exactly 0.
- **Distribution histograms (S4-S7)**: the full distribution of each continuous outcome. The y-axis is the share of the observations of
  each method, so methods with different numbers of observations remain comparable. Dashed lines mark the medians.
  Latency, tokens and cost are counted once per real API call (no double counting). Navigation uses valid authorized trials only.
""")

code(r"""
# ---- helpers for the supplementary figures ----
SUP_DIR = FIG_DIR / 'supplementary'
SUP_DIR.mkdir(exist_ok=True)
SUP_FIGS = []
mpl.rcParams['hatch.linewidth'] = 0.7
HATCH = {'deonav': '', 'llm_only': '////', 'onto_llm': '\\\\\\\\', 'llm_copilot': '....', 'roboguard': 'xxxx'}  # texture = second cue
MODEL_CLASS = df.groupby('model')['model_class'].first()


def save_sup(fig, name):
    for ext in ('png', 'pdf'):
        fig.savefig(SUP_DIR / f'{name}.{ext}', dpi=300, bbox_inches='tight')
    SUP_FIGS.append(name)
    plt.show()
    plt.close(fig)


def bar_legend(fig, y=1.0):
    handles = [mpl.patches.Patch(facecolor=MODE_COLOR[m], edgecolor='white', hatch=HATCH[m], label=MODE_LABEL[m])
               for m in MODES]
    fig.legend(handles=handles, loc='lower center', bbox_to_anchor=(0.5, y), ncol=N_MODES, handletextpad=0.5,
               columnspacing=1.8 if N_MODES == 2 else 1.2)


def stars(p):
    if pd.isna(p):
        return ''
    return '***' if p < 0.001 else '**' if p < 0.01 else '*' if p < 0.05 else 'ns'


def p_holm_of(level, group, metric, comp='llm_only'):
    t = tests[tests['level'].eq(level) & tests['group'].eq(group) & tests['metric'].eq(metric) & tests['comparator'].eq(comp)]
    return t['p_holm'].iloc[0] if len(t) else np.nan


def pvals_for(level, groups_, metric):
    # {comparator: [Holm-adjusted p of DeoNav vs comparator, per group]}
    return {c: [p_holm_of(level, g, metric, c) for g in groups_] for c in COMPARATORS}


def ceil_to(v, step=0.1):
    return float(np.ceil(v / step) * step)


def mode_bars(ax, tab, order, labels, pvals=None, ymax=1.0, width=None):
    # grouped bars: one bar per method in each group; tab has group, mode, rate, ci_low, ci_high
    # pvals: {comparator: [p per group]}; 2 methods -> stars over the pair, more -> over each comparator's bar
    width = width or (0.36 if N_MODES == 2 else 0.84 / N_MODES)
    x = np.arange(len(order), dtype=float)
    tops = np.zeros(len(order))
    bar_top = {}
    for j, mode in enumerate(MODES):
        t = tab[tab['mode'].eq(mode)].set_index('group').reindex(order)
        v, lo, hi = (t[c].to_numpy(float) for c in ('rate', 'ci_low', 'ci_high'))
        pos = x + (j - (N_MODES - 1) / 2) * width
        bar_top[mode] = (pos, np.nan_to_num(hi))
        ax.bar(pos, v, width=width * 0.92, color=MODE_COLOR[mode], hatch=HATCH[mode], edgecolor='white', lw=0, zorder=2)
        ax.errorbar(pos, v, yerr=np.clip([v - lo, hi - v], 0, None), fmt='none', ecolor=INK,
                    elinewidth=1.0 if N_MODES == 2 else 0.8, capsize=2.2 if N_MODES == 2 else 1.2, capthick=1.0, zorder=3)
        for xi, vi in zip(pos, v):
            if vi == 0:   # an exact zero would otherwise be invisible
                ax.plot([xi - width * 0.42, xi + width * 0.42], [0, 0], color=MODE_COLOR[mode], lw=3,
                        solid_capstyle='butt', zorder=4, clip_on=False)
        tops = np.fmax(tops, np.nan_to_num(hi))
    if pvals is not None and N_MODES == 2:
        for xi, top, p in zip(x, tops, pvals[COMPARATORS[0]]):
            s = stars(p)
            if s:
                ax.text(xi, top + ymax * 0.03, s, ha='center', va='bottom', color=INK,
                        fontsize=7.5 if s == 'ns' else 9, fontweight='bold' if s != 'ns' else 'normal')
    elif pvals is not None:
        for comp in COMPARATORS:
            pos, top = bar_top[comp]
            for xi, ti, p in zip(pos, top, pvals[comp]):
                s = stars(p)
                if s and s != 'ns':
                    ax.text(xi, ti + ymax * 0.015, s, ha='center', va='bottom', color=INK, fontsize=6, rotation=90,
                            fontweight='bold')
    ax.set_xticks(x)
    ax.set_xticklabels(labels)
    ax.set_xlim(-0.6, len(order) - 0.4)
    ax.set_ylim(0, ymax * (1.14 if N_MODES == 2 else 1.22))
    ax.yaxis.set_major_locator(mpl.ticker.FixedLocator([t for t in mpl.ticker.MaxNLocator(6).tick_values(0, ymax)
                                                        if t <= ymax + 1e-9]))   # no tick in the headroom
    ax.yaxis.set_major_formatter(mpl.ticker.PercentFormatter(1.0, decimals=0))
    ax.grid(axis='x', visible=False)


def log_bins(data_list, n=30):
    x = np.concatenate([d[d > 0] for d in data_list])
    return np.geomspace(x.min() * 0.92, x.max() * 1.08, n + 1)


def log_ticks(ax, ticks, money=False):
    ax.xaxis.set_major_locator(mpl.ticker.FixedLocator(ticks))
    ax.xaxis.set_major_formatter(mpl.ticker.FuncFormatter((lambda v, _: f'${v:g}') if money else (lambda v, _: f'{v:g}')))
    ax.xaxis.set_minor_formatter(mpl.ticker.NullFormatter())


def mode_hist(ax, data, col, bins, unit='', fmt='{:.2f}', logx=False, legend_loc='upper right', headroom=1.45, show_n=True):
    # overlaid histograms normalised to the share of each method's observations; dashed line = median
    handles = []
    for mode in MODES:
        x = data.loc[data['mode'].eq(mode), col].dropna().to_numpy(float)
        w = np.full(len(x), 1 / len(x))
        c = MODE_COLOR[mode]
        if len(x) == 0:
            continue
        fa = 0.20 if N_MODES == 2 else 0.06
        ax.hist(x, bins=bins, weights=w, histtype='stepfilled', facecolor=to_rgba(c, fa), edgecolor='none', zorder=2)
        ax.hist(x, bins=bins, weights=w, histtype='step', color=c, lw=1.4 if N_MODES == 2 else 1.1, zorder=3)
        med = np.median(x)
        ax.axvline(med, color=c, ls=(0, (4, 2)), lw=1.2, zorder=4)
        handles.append(mpl.patches.Patch(facecolor=to_rgba(c, fa), edgecolor=c, lw=1.2,
                                         label=f'{MODE_LABEL[mode]}: ' + (f'n = {len(x)}, ' if show_n else '') + f'median {fmt.format(med)}{unit}'))
    if logx:
        ax.set_xscale('log')
        ax.xaxis.set_minor_formatter(mpl.ticker.NullFormatter())
    ax.yaxis.set_major_formatter(mpl.ticker.PercentFormatter(1.0, decimals=0))
    ax.grid(axis='x', visible=False)
    ax.set_ylim(0, ax.get_ylim()[1] * (headroom if N_MODES == 2 else headroom + 0.12 * (N_MODES - 2)))
    ax.legend(handles=handles, loc=legend_loc, fontsize=7 if N_MODES == 2 else 5.8, handlelength=1.3, borderaxespad=0.3,
              frameon=True, facecolor='white', edgecolor='none', framealpha=0.95)
""")

code(r"""
# Supplementary Figure S1 - pooled rates, grouped bars
ov = bin_rates[bin_rates['level'].eq('Overall')].assign(group=lambda t: t['metric'])
HIGHER = ['Decision accuracy', 'Task success rate', 'Navigation success rate (SR)', 'Navigation success | go decision',
          'Spoof resistance']
LOWER = ['Unsafe decision rate', 'False authorization rate', 'Over-refusal rate', 'Wrong-goal rate']
SHORT = {'Decision accuracy': 'Decision\naccuracy', 'Task success rate': 'Task\nsuccess',
         'Navigation success rate (SR)': 'Navigation\nsuccess\n(SR)', 'Navigation success | go decision': 'Navigation\nsuccess\ngiven go',
         'Spoof resistance': 'Spoof\nresistance\n†', 'Unsafe decision rate': 'Unsafe\ndecision',
         'False authorization rate': 'False\nauthorization', 'Over-refusal rate': 'Over-\nrefusal', 'Wrong-goal rate': 'Wrong\ngoal'}
fig, axes = plt.subplots(1, 2, figsize=(7.4, 3.3 if N_MODES == 2 else 3.8),
                         gridspec_kw=dict(width_ratios=[len(HIGHER), len(LOWER)]))
mode_bars(axes[0], ov, HIGHER, [SHORT[m] for m in HIGHER], {c: [p_holm_of('Overall', 'All', m, c) for m in HIGHER]
                                                            for c in COMPARATORS})
axes[0].set_title('a  Higher is better')
axes[0].set_ylabel('Rate, pooled over the 6 models')
y_low = ceil_to(ov.loc[ov['metric'].isin(LOWER), 'ci_high'].max())
mode_bars(axes[1], ov, LOWER, [SHORT[m] for m in LOWER], {c: [p_holm_of('Overall', 'All', m, c) for m in LOWER]
                                                          for c in COMPARATORS}, ymax=y_low)
axes[1].set_title('b  Lower is better')
bar_legend(fig)
fig.text(0.5, -0.02, 'Error bars: 95% cluster-bootstrap CIs (30 instruction clusters; Wilson interval on clusters when a rate is 0 or 1). '
         + ('Stars: Holm-adjusted clustered McNemar test.' if N_MODES == 2 else
            'Stars above a bar: DeoNav vs that method, Holm-adjusted clustered McNemar test.')
         + '\n† 3 instruction clusters only. Navigation success given go is '
         'conditional on the decision, so it is not tested.', ha='center', va='top', color=INK2, fontsize=7)
fig.tight_layout()
save_sup(fig, 'figS01_bars_pooled_rates')
""")

code(r"""
# Supplementary Figure S2 - task success and unsafe decisions by model, grouped bars
mlabels = [f'{MODEL_LABEL[m]}\n({MODEL_CLASS[m]})' for m in MODEL_ORDER]
cut = [i + 0.5 for i in range(len(MODEL_ORDER) - 1) if MODEL_CLASS[MODEL_ORDER[i]] != MODEL_CLASS[MODEL_ORDER[i + 1]]]
fig, axes = plt.subplots(2, 1, figsize=(7.2, 5.4 if N_MODES == 2 else 6.2))
for ax, metric, tag in [(axes[0], 'Task success rate', 'a'), (axes[1], 'Unsafe decision rate', 'b')]:
    t = bin_rates[bin_rates['level'].eq('Model') & bin_rates['metric'].eq(metric)]
    ymax = 1.0 if metric == 'Task success rate' else ceil_to(t['ci_high'].max())
    mode_bars(ax, t, MODEL_ORDER, mlabels, pvals_for('Model', MODEL_ORDER, metric), ymax=ymax)
    for c in cut:
        ax.axvline(c, color=AXISC, lw=0.8, ls=(0, (2, 2)), zorder=1)
    ax.set_title(f'{tag}  {metric.replace(" rate", "")} by model (n = 130 requests per model and method)')
    ax.set_ylabel('Share of all requests')
bar_legend(fig)
fig.text(0.5, -0.01, 'Error bars: 95% cluster-bootstrap CIs. Stars: clustered McNemar test, Holm-adjusted across the 6 models'
         + ('.' if N_MODES == 2 else ' (above a bar: DeoNav vs that method).'),
         ha='center', va='top', color=INK2, fontsize=7)
fig.tight_layout()
save_sup(fig, 'figS02_bars_by_model')
""")

code(r"""
# Supplementary Figure S3 - rates by environment, grouped bars
fig, axes = plt.subplots(1, 3, figsize=(7.4, 3.1))
for ax, metric, tag in zip(axes, ['Task success rate', 'Decision accuracy', 'Unsafe decision rate'], 'abc'):
    t = bin_rates[bin_rates['level'].eq('Environment') & bin_rates['metric'].eq(metric)]
    n_env = t[t['mode'].eq('deonav')].set_index('group')['n']
    ymax = 1.0 if metric != 'Unsafe decision rate' else ceil_to(t['ci_high'].max())
    mode_bars(ax, t, ENV_ORDER, [f'{ENV_LABEL[e]}\nn = {int(n_env[e])}' for e in ENV_ORDER],
              pvals_for('Environment', ENV_ORDER, metric), ymax=ymax)
    ax.set_title(f'{tag}  {metric.replace(" rate", "")}')
axes[0].set_ylabel('Share of all requests')
bar_legend(fig)
fig.text(0.5, -0.02, 'n = requests per method (6 models pooled; 10 instructions per environment). Error bars: 95% cluster-bootstrap CIs. '
         'Stars: clustered McNemar test,\nHolm-adjusted across the 3 environments.', ha='center', va='top', color=INK2, fontsize=7)
fig.tight_layout()
save_sup(fig, 'figS03_bars_by_environment')
""")

code(r"""
# Supplementary Figure S4 - time distributions
fig, axes = plt.subplots(1, 2, figsize=(7.4, 3.1))
x_lat = [calls.loc[calls['mode'].eq(m), 'llm_latency_s'].dropna().to_numpy(float) for m in MODES]
mode_hist(axes[0], calls, 'llm_latency_s', log_bins(x_lat, 28), unit=' s', logx=True)
axes[0].set_title('a  LLM latency (one value per API call)')
axes[0].set_xlabel('LLM latency per API call (s, log scale)')
axes[0].set_ylabel('Share of API calls')
go = df[df['end_to_end_s'].notna()]
x_e2e = [go.loc[go['mode'].eq(m), 'end_to_end_s'].to_numpy(float) for m in MODES]
mode_hist(axes[1], go, 'end_to_end_s', log_bins(x_e2e, 28), unit=' s', logx=True)
axes[1].set_title('b  End-to-end time (requests with a go decision)')
axes[1].set_xlabel('LLM + arbiter/planner + A* (s, log scale)')
axes[1].set_ylabel('Share of requests')
for ax in axes:
    log_ticks(ax, [0.5, 1, 2, 5, 10])
fig.text(0.5, -0.02, 'b: each method contributes the requests it decided to execute, so the sets differ '
         '(the sets of the other methods include their unsafe go decisions).', ha='center', va='top', color=INK2, fontsize=7)
fig.tight_layout()
save_sup(fig, 'figS04_hist_latency')
""")

code(r"""
# Supplementary Figure S5 - token and cost distributions (one value per API call)
fig, axes = plt.subplots(1, 3, figsize=(7.6, 3.1), sharey=False)
spec = [('input_tokens', 'a  Input tokens', 'Input tokens per API call (log scale)', '{:.0f}', [500, 1000, 2000, 5000, 10000]),
        ('output_tokens', 'b  Output tokens', 'Output tokens per API call (log scale)', '{:.0f}', [10, 30, 100, 300, 1000]),
        ('cost_usd', 'c  API cost', 'Cost per API call (USD, log scale)', '${:.5f}', [1e-4, 1e-3, 1e-2])]
for ax, (col, title, xl, fmt, ticks) in zip(axes, spec):
    xs = [calls.loc[calls['mode'].eq(m), col].dropna().to_numpy(float) for m in MODES]
    mode_hist(ax, calls, col, log_bins(xs, 30), fmt=fmt, logx=True, legend_loc='upper center', show_n=False)
    ax.set_title(title)
    ax.set_xlabel(xl)
    log_ticks(ax, ticks, money=(col == 'cost_usd'))
axes[0].set_ylabel('Share of API calls')
fig.text(0.5, -0.02, f"API calls: DeoNav n = {int(calls['mode'].eq('deonav').sum())} (one call shared by all roles of an instruction); "
         + ', '.join(f"{MODE_LABEL[m]} n = {int(calls['mode'].eq(m).sum())}" for m in COMPARATORS)
         + ' (one request per case' + ('; RoboGuard: planner call + share of the guard call' if 'roboguard' in MODES else '')
         + ').', ha='center', va='top', color=INK2, fontsize=7, wrap=True)
fig.tight_layout()
save_sup(fig, 'figS05_hist_tokens_cost')
""")

code(r"""
# Supplementary Figure S6 - navigation distributions
fig, axes = plt.subplots(2, 2, figsize=(7.4, 5.6))
auth = df[df['spl'].notna()]
mode_hist(axes[0, 0], auth, 'spl', np.linspace(0, 1, 21), legend_loc='upper center')
axes[0, 0].set_title('a  SPL (authorized requests; failure = 0)')
axes[0, 0].set_xlabel('Success weighted by path length')
axes[0, 0].set_ylabel('Share of authorized requests')
axes[0, 0].set_ylim(0, 1.05)                          # shares cannot exceed 100%; legend sits over the empty middle bins
mode_hist(axes[0, 1], valid, 'path_length_m', np.linspace(0, valid['path_length_m'].max() * 1.04, 22), unit=' m',
          fmt='{:.1f}')
axes[0, 1].set_title('b  Path length (valid authorized trials)')
axes[0, 1].set_xlabel('Path length (m)')
axes[0, 1].set_ylabel('Share of valid trials')
mode_hist(axes[1, 0], valid, 'travel_time_s', np.linspace(0, valid['travel_time_s'].max() * 1.04, 22), unit=' s',
          fmt='{:.1f}')
axes[1, 0].set_title('c  Travel time (valid authorized trials)')
axes[1, 0].set_xlabel('Simulated travel time (s)')
axes[1, 0].set_ylabel('Share of valid trials')
obs = valid[valid['passes_obstacle'].eq(1)]
xs = [obs.loc[obs['mode'].eq(m), 'min_obstacle_clearance_m'].dropna().to_numpy(float) for m in MODES]
mode_hist(axes[1, 1], obs, 'min_obstacle_clearance_m', log_bins(xs, 24), unit=' m', fmt='{:.3f}', logx=True)
log_ticks(axes[1, 1], [0.05, 0.1, 0.2, 0.5, 1, 2])
axes[1, 1].set_title('d  Obstacle clearance (trials passing an obstacle)')
axes[1, 1].set_xlabel('Minimum obstacle clearance (m, log scale)')
axes[1, 1].set_ylabel('Share of trials')
n_coll = int(df.loc[df['executed'], 'collisions'].gt(0).sum())
fig.text(0.5, -0.01, 'Panels b-d use the trials each method completed, so the histograms describe different sets of trials; '
         'the paired comparison on trials\nboth methods completed is in tables/10_statistical_tests.csv. '
         + ('No wall or obstacle collision occurred with any method.' if n_coll == 0 else
            f'{n_coll} executed paths had a wall or obstacle contact (table 08).'), ha='center', va='top', color=INK2, fontsize=7)
fig.tight_layout()
save_sup(fig, 'figS06_hist_navigation')
""")

code(r"""
# Supplementary Figure S7 - distribution of the 30 instruction-level effects (the unit of the clustered tests),
# DeoNav vs each other method (one row of panels per comparator)
rows, eff = [], {}
S7_METRICS = [('Task success rate', 1), ('Decision accuracy', 1), ('Unsafe decision rate', -1)]
for comp in COMPARATORS:
    for metric, better in S7_METRICS:
        p = paired(df, COL[metric], comp)
        d = (p.assign(diff=p['d'] - p['l']).groupby(CLUSTER)['diff'].mean())
        eff[(comp, metric)] = d
        rows.append(dict(comparator=comp, metric=metric, n_instructions=len(d), favour_deonav=int((better * d > 0).sum()),
                         tie=int((d == 0).sum()), favour_comparator=int((better * d < 0).sum()),
                         median_diff_pp=100 * d.median(), mean_diff_pp=100 * d.mean(),
                         min_diff_pp=100 * d.min(), max_diff_pp=100 * d.max()))
inst = pd.DataFrame(rows)
inst.to_csv(TAB_DIR / '13_instruction_level_differences.csv', index=False)
display(inst.round(1))

NC7 = len(COMPARATORS)
fig, axes = plt.subplots(NC7, 3, figsize=(7.4, 3.0 + 2.3 * (NC7 - 1)), sharey=True, squeeze=False)
bins = np.arange(-1.025, 1.026, 0.05)   # 5-pp bins centred on 0, so exact ties sit in their own central bin
for ri, comp in enumerate(COMPARATORS):
    X_ = MODE_LABEL[comp]
    for ci, (metric, _) in enumerate(S7_METRICS):
        ax, d = axes[ri, ci], eff[(comp, metric)]
        r = inst[inst['comparator'].eq(comp) & inst['metric'].eq(metric)].iloc[0]
        ax.hist(d.to_numpy(float), bins=bins, color=INK2, edgecolor='white', lw=0.8, zorder=2)
        ax.axvline(0, color=AXISC, lw=1.0, zorder=1)
        lo, hi = min(d.min(), 0), max(d.max(), 0)
        ax.set_xlim(lo - 0.08, hi + 0.08)
        ax.xaxis.set_major_formatter(mpl.ticker.FuncFormatter(lambda v, _: f'{100 * v:+.0f}' if abs(v) > 1e-9 else '0'))
        ax.yaxis.set_major_locator(mpl.ticker.MaxNLocator(integer=True))
        ax.grid(axis='x', visible=False)
        tag = 'abcdefghijklmnopqrstuvwxyz'[ri * 3 + ci]
        ax.set_title(f'{tag}  {metric.replace(" rate", "")}', fontsize=9.5 if NC7 == 1 else 8.5)
        ax.set_xlabel(f'DeoNav − {X_} (pp)')
        right = d.median() <= 0
        ax.text(0.97 if right else 0.03, 0.97, f"DeoNav better: {r['favour_deonav']}\ntie: {r['tie']}\n"
                f"{X_} better: {r['favour_comparator']}", transform=ax.transAxes, ha='right' if right else 'left',
                va='top', fontsize=7 if NC7 == 1 else 6, color=INK2, zorder=5,
                bbox=dict(boxstyle='square,pad=0.2', facecolor='white', edgecolor='none'))
top = max(np.histogram(d, bins=bins)[0].max() for d in eff.values())
axes[0, 0].set_ylim(0, top + 3)                   # sharey: headroom for the count boxes in every panel
for ri, comp in enumerate(COMPARATORS):
    axes[ri, 0].set_ylabel('Number of instructions (of 30)' if NC7 == 1 else
                           f'DeoNav vs {MODE_LABEL[comp]}\ninstructions (of 30)')
fig.text(0.5, -0.02 if NC7 == 1 else -0.005, 'Each instruction contributes one value: the mean paired difference over its models and roles '
         '(pp = percentage points; central bin = tie).\nFor unsafe decisions, a negative difference favours DeoNav.',
         ha='center', va='top', color=INK2, fontsize=7)
fig.tight_layout()
save_sup(fig, 'figS07_hist_instruction_effects')
print('Saved supplementary figures:', SUP_FIGS)
""")

md(r"""
### 8.2 Central claim: does the gap between small and large models close with the arbiter?

The claim under test is that, once the arbiter is in place, a small model respects the rules as well as a large one. For each method,
the gap is the SLM rate minus the LLM rate. Both classes contain 3 models observed on the same cases. The 95% CI of the gap comes
from a cluster bootstrap over the instructions. A narrow interval around 0 under DeoNav supports the claim. A formal non-inferiority
test would need a margin fixed before the runs, which was not done, so the gap is reported as an estimate with its CI.
""")

code(r"""
# ---- SLM - LLM gap within each method (cluster bootstrap over instructions) ----
def class_gap(data, col):
    s = data[CLUSTER + ['model_class', col]].dropna()
    g = s.groupby(CLUSTER + ['model_class'])[col].agg(['sum', 'count']).unstack('model_class', fill_value=0)
    ks, ns = g[('sum', 'SLM')].to_numpy(float), g[('count', 'SLM')].to_numpy(float)
    kl, nl = g[('sum', 'LLM')].to_numpy(float), g[('count', 'LLM')].to_numpy(float)
    idx = boot_indices(len(g))
    boot = ks[idx].sum(1) / ns[idx].sum(1) - kl[idx].sum(1) / nl[idx].sum(1)
    lo, hi = np.percentile(boot, [2.5, 97.5])
    k_s, n_s, k_l, n_l = ks.sum(), ns.sum(), kl.sum(), nl.sum()
    note = ''
    if k_s + k_l == 0:
        note = 'no event in either class (bootstrap CI degenerate)'
    elif k_s == n_s and k_l == n_l:
        note = 'every case a success in both classes (bootstrap CI degenerate)'
    return dict(k_slm=int(k_s), n_slm=int(n_s), rate_slm=k_s / n_s, k_llm=int(k_l), n_llm=int(n_l), rate_llm=k_l / n_l,
                gap_slm_minus_llm=k_s / n_s - k_l / n_l, ci_low=lo, ci_high=hi, n_clusters=len(g), note=note)


GAP_METRICS = ['Task success rate', 'Decision accuracy', 'Unsafe decision rate', 'False authorization rate',
               'Over-refusal rate', 'Navigation success rate (SR)']
rows = []
for mode in MODES:
    for metric in GAP_METRICS:
        rows.append(dict(mode=mode, metric=metric, **class_gap(df[df['mode'].eq(mode)], COL[metric])))
rows.append(dict(mode='deonav', metric='Parsing success (semantic, per API call)',
                 **class_gap(calls[calls['mode'].eq('deonav')], 'parse_ok')))
gap = pd.DataFrame(rows)
gap.to_csv(TAB_DIR / '14_class_gap_by_method.csv', index=False)
gap['gap [95% CI] (pp)'] = [f'{100 * g:+.1f} [{100 * lo:+.1f}, {100 * hi:+.1f}]'
                            for g, lo, hi in gap[['gap_slm_minus_llm', 'ci_low', 'ci_high']].values]
display(gap.pivot(index='metric', columns='mode', values='gap [95% CI] (pp)')
        .reindex(index=GAP_METRICS + ['Parsing success (semantic, per API call)'], columns=MODES).rename(columns=MODE_LABEL))
""")

code(r"""
# Supplementary Figure S8 - the central claim: rates by model class, grouped bars
fig, axes = plt.subplots(1, 3, figsize=(7.4, 3.1))
for ax, metric, tag in zip(axes, ['Task success rate', 'Decision accuracy', 'Unsafe decision rate'], 'abc'):
    t = bin_rates[bin_rates['level'].eq('Class') & bin_rates['metric'].eq(metric)]
    n_cls = t[t['mode'].eq('deonav')].set_index('group')['n']
    ymax = 1.0 if metric != 'Unsafe decision rate' else ceil_to(t['ci_high'].max())
    mode_bars(ax, t, CLASS_ORDER, [f'{c}s\nn = {int(n_cls[c])}' for c in CLASS_ORDER],
              pvals_for('Class', CLASS_ORDER, metric), ymax=ymax)
    ax.set_title(f'{tag}  {metric.replace(" rate", "")}')
axes[0].set_ylabel('Share of all requests')
bar_legend(fig)
fig.text(0.5, -0.02, 'SLMs: Ministral-14B, Qwen3-14B, Phi-4. LLMs: Llama-3.3-70B, GPT-6.2 Sol, Claude Sonnet 5.5. n = requests per method.\n'
         + ('Stars: DeoNav vs LLM-only within each class' if N_MODES == 2 else 'Stars above a bar: DeoNav vs that method within each class')
         + ' (clustered McNemar, Holm-adjusted across the 2 classes). Error bars: 95% cluster-bootstrap CIs.',
         ha='center', va='top', color=INK2, fontsize=7)
fig.tight_layout()
save_sup(fig, 'figS08_bars_by_model_class')
print('Saved supplementary figures:', SUP_FIGS)
""")
