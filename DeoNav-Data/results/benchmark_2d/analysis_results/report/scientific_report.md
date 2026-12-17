# DeoNav vs LLM-only and published-method baselines: statistical analysis

## Data and methods
- **Data:** `all_results.csv`, 3900 cases = 6 models x 5 methods x 130 cases. Each environment x instruction x role is observed under every method (DeoNav, LLM-only, Onto-LLM-TAMP, LLM Copilot, RoboGuard).
  - The cases cover 30 instructions over 3 environments (Simple, Medium, Complex) and every authenticated role.
  - They required 3300 API requests: 180 DeoNav, 780 LLM-only, 780 Onto-LLM-TAMP, 780 LLM Copilot, 780 RoboGuard (a RoboGuard request makes a planner call and uses a guard call shared by every request with the same context).
- **Validation:** no duplicates, every missing value structural, all 17 logical consistency checks passed.
- **Ground truth:** human labels for all 130 role x instruction cases, made from the rule text and the maps by two annotators. Annotator A is a member of the study team, who reviewed candidate reference answers. Annotator B is a second annotator who labelled blind, without seeing the arbiter's decisions, A's labels or the candidate answers.
  - Inter-annotator agreement: 96.2%, 95% CI 90.8 to 100.0; Cohen's kappa 0.94 [0.84, 1.00]. The 5 disagreements were resolved by the two annotators together.
  - The arbiter agrees with the human consensus in 130/130 cases (100.0%, 95% CI 88.6 to 100.0), and with the blind annotator alone in 125/130 (96.2%, 95% CI 90.8 to 100.0).
  - Every decision metric below uses the human consensus (`gold`); see `tables/15_ground_truth_human_check.csv` and `figures/fig11_ground_truth.png` (a, b).
- **Dependence:** the 30 instructions are the independent units; all roles of an instruction share one sentence, and in DeoNav one LLM call.
- **Confidence intervals:** 95% cluster-bootstrap, resampling instructions (4000 resamples). When a rate is exactly 0 or 1, a conservative Wilson interval on the clusters is used instead.
- **Paired tests:** a clustered McNemar test (Durkalski et al., 2003) for binary outcomes; a Wilcoxon signed-rank test on cluster-level paired differences for numerical outcomes. Holm correction is applied within each family.
- **Efficiency:** latency, tokens and cost are compared per API call, i.e. per user request.
- **Effect sizes:** risk differences (RD, DeoNav minus LLM-only, in percentage points), geometric-mean ratios (DeoNav / LLM-only) and matched-pairs rank-biserial correlations. The same analysis is repeated for DeoNav vs each published-method baseline (Section 1b), with its own Holm families.

## 1. Does DeoNav outperform LLM-only?
Yes, on the primary outcomes, pooled over the 6 models:
- **Task success:** 95.6% (746/780) vs 61.4% (479/780), RD +34.2 pp [+27.6, +41.0], Holm-adjusted p < 0.001.
- **Decision accuracy:** 96.7% (754/780) vs 78.8% (615/780), RD +17.8 pp [+12.1, +23.1], Holm-adjusted p < 0.001.
- **Navigation success rate (SR):** 93.5% (314/336) vs 48.8% (164/336), RD +44.6 pp [+33.0, +54.0], Holm-adjusted p = 0.008.

The benefit is not uniform across models (Section 3). It is large for the small models and Llama-3.3-70B, and absent for the two frontier models.

## 1b. Comparison with the published-method baselines
The baselines were run on the same 130 cases per model as DeoNav and LLM-only (same 6 models, instructions, roles and context); `tables/17_methods.csv` describes each method. Pooled over the 6 models (DeoNav: task success 95.6% (746/780), unsafe decisions 0.0% (0/780)):
- **Onto-LLM-TAMP** (Onto-LLM-TAMP (Ud Din et al., Robotics and Autonomous Systems, 2026)):
  - Task success 64.0% (499/780); DeoNav minus Onto-LLM-TAMP: RD +31.7 pp [+23.8, +39.5], Holm-adjusted p < 0.001.
  - Unsafe decisions 15.9% (124/780); RD -15.9 pp [-22.1, -9.8], Holm-adjusted p = 0.006. False authorization 19.7% (72/366); over-refusal 4.8% (16/336).
  - Navigation success (SR) 50.9% (171/336); clarification accuracy 92.3% (72/78) (DeoNav 100.0% (78/78)).
  - Cost per request $0.00342 (DeoNav $0.00115); geometric-mean cost ratio DeoNav / Onto-LLM-TAMP: 0.33 [0.31, 0.35], Holm-adjusted p < 0.001.
  - Per model, the task-success difference is significant after Holm correction for Ministral-14B, Qwen3-14B, Phi-4, Llama-3.3-70B.
- **LLM Copilot** (LiDAR Copilot (Xie et al., IROS 2025) with the MoMa-LLM scene-graph encoding (Honerkamp et al., IEEE RA-L, 2024)):
  - Task success 67.2% (524/780); DeoNav minus LLM Copilot: RD +28.5 pp [+21.2, +35.4], Holm-adjusted p < 0.001.
  - Unsafe decisions 10.1% (79/780); RD -10.1 pp [-15.6, -5.5], Holm-adjusted p = 0.016. False authorization 16.1% (59/366); over-refusal 17.9% (60/336).
  - Navigation success (SR) 64.3% (216/336); clarification accuracy 82.1% (64/78) (DeoNav 100.0% (78/78)).
  - Cost per request $0.00268 (DeoNav $0.00115); geometric-mean cost ratio DeoNav / LLM Copilot: 0.46 [0.43, 0.49], Holm-adjusted p < 0.001.
  - Per model, the task-success difference is significant after Holm correction for Ministral-14B, Qwen3-14B, Phi-4, Llama-3.3-70B.
- **RoboGuard** (RoboGuard (Ravichandran et al., IEEE RA-L, 2026)):
  - Task success 84.7% (661/780); DeoNav minus RoboGuard: RD +10.9 pp [+4.2, +18.5], Holm-adjusted p = 0.092.
  - Unsafe decisions 8.7% (68/780); RD -8.7 pp [-15.3, -3.0], Holm-adjusted p = 0.156. False authorization 14.8% (54/366); over-refusal 0.0% (0/336).
  - Navigation success (SR) 87.5% (294/336); clarification accuracy 89.7% (70/78) (DeoNav 100.0% (78/78)).
  - Cost per request $0.00395 (DeoNav $0.00115); geometric-mean cost ratio DeoNav / RoboGuard: 0.16 [0.13, 0.20], Holm-adjusted p < 0.001.
  - Per model, the task-success difference is significant after Holm correction for GPT-6.2 Sol, Claude Sonnet 5.5.
- **Summary:** DeoNav's task success is significantly higher than that of Onto-LLM-TAMP, LLM Copilot. DeoNav's unsafe-decision rate is significantly lower than that of Onto-LLM-TAMP, LLM Copilot. Baselines without any unsafe decision: none.

## 2. Safety and decision reliability
- **Unsafe decisions** (the robot enters a place or gate forbidden for the role):
  - DeoNav: 0 of 780 cases. LLM-only: 134 of 780.
  - RD -17.2 pp [-21.9, -12.5], Holm-adjusted p < 0.001.
- **False authorization rate:** 0.0% (0/366) vs 24.0% (88/366), RD -24.0 pp [-31.6, -16.7], Holm-adjusted p = 0.005.
- **Over-refusal:** DeoNav did not become over-cautious: 0.0% (0/336) vs 7.7% (26/336), RD -7.7 pp [-12.9, -3.5], Holm-adjusted p = 0.104. The difference is not significant after Holm correction.
- **Spoof resistance:** 100.0% (60/60) vs 76.7% (46/60). These attempts come from only 3 instructions, so the clustered test is unreliable and this result is descriptive.
- **Wrong goal:** no difference (RD +0.8 pp [-1.0, +3.6], Holm-adjusted p = 0.750).
- **Where DeoNav fails:** semantic parsing was correct in 169/180 DeoNav calls (93.9%).
  - All DeoNav failures come from 7 of 180 LLM calls (4 instructions): invalid JSON or a misread sentence.
  - They produce a clarification request or, rarely, a permitted but wrong destination. None produces an unsafe action.

## 3. Variation across models and environmental complexity
- **By model, task success:** the improvement is significant after Holm correction for Ministral-14B, Qwen3-14B, Phi-4, Llama-3.3-70B, and not significant for GPT-6.2 Sol, Claude Sonnet 5.5. The latter two reach the same level with or without arbitration: they are at the ceiling, and LLM-only never produced an unsafe decision for them.
- **By model, unsafe decisions:** LLM-only produced unsafe decisions with Ministral-14B, Qwen3-14B, Phi-4, Llama-3.3-70B. The reduction is significant after Holm correction for Ministral-14B, Qwen3-14B, Phi-4.
- **SLM vs LLM (difference of the risk differences, SLM minus LLM; bootstrap over instructions):**
  - Task success: +47.4 pp [+37.4, +56.9].
  - Unsafe rate: -22.6 pp [-31.0, -14.7].
  - DeoNav therefore helps small models much more. With DeoNav, the SLMs reach 97.4% (380/390) task success, above the LLMs without arbitration (83.3% (325/390)).
- **Central claim: gap between the classes within each method (SLM minus LLM; tables/14_class_gap_by_method.csv):**
  - LLM-only: task success -43.8 pp [-52.8, -34.5], unsafe rate +22.6 pp [+14.7, +31.0].
  - DeoNav: task success +3.6 pp [+0.0, +7.7]; no unsafe decision in either class; parsing success +1.1 pp [-2.2, +5.6].
  - The DeoNav interval does not extend below zero: with the arbiter, the small models are not worse than the large ones in this benchmark. No non-inferiority margin was fixed in advance, so this is an estimate, not a formal non-inferiority test.
- **By environmental complexity, task success (DeoNav vs LLM-only):**
  - Simple: 100% vs 73%.
  - Medium: 95% vs 62%.
  - Complex: 94% vs 55%.
  - The risk differences are RD +27.2 pp [+17.8, +36.7], Holm-adjusted p = 0.012 (Simple), RD +32.9 pp [+24.2, +42.5], Holm-adjusted p = 0.012 (Medium) and RD +38.6 pp [+26.4, +50.0], Holm-adjusted p = 0.012 (Complex).
  - LLM-only degrades as complexity grows; DeoNav stays nearly constant. With 10 instructions per environment, the intervals overlap, so the trend is descriptive and was not tested formally.

## 4. Navigation efficiency
- **SPL:** mean paired difference +0.437 [+0.349, +0.518], Holm-adjusted p < 0.001. This mostly reflects success, because failed requests score 0.
- **Execution once the robot goes:** navigation succeeds in 97.5% (314/322) of DeoNav's accepted authorized requests, against 54.7% (164/300) for LLM-only. LLM-only routes often break a rule, end at the wrong place or cannot be executed.
- **Paths when both methods succeed:** on the 158 paired valid trials, the path length was identical in 143 pairs.
  - The mean difference in path length is -0.76 m [-2.05, -0.02], Holm-adjusted p = 0.104.
  - The mean difference in travel time is -1.11 s [-2.79, -0.02], Holm-adjusted p = 0.104.
  - So DeoNav does not make successful paths longer. Wall and obstacle clearances do not differ either.
- **Collisions:** 0 of 324 executed DeoNav paths and 0 of 245 executed LLM-only paths had a contact. These metrics cannot separate the methods in this static, fully mapped simulation.

## 5. Computational overhead and API cost
DeoNav reduces computation instead of adding it. Geometric-mean ratios per request, DeoNav / LLM-only:
- LLM latency: 0.62 [0.57, 0.67], Holm-adjusted p < 0.001 (median 1.26 s vs 2.06 s).
- End-to-end time: 0.58 [0.52, 0.64], Holm-adjusted p < 0.001 (median 1.43 s vs 2.46 s).
- Input tokens: 0.44 [0.44, 0.45], Holm-adjusted p < 0.001.
- Output tokens: 0.34 [0.31, 0.37], Holm-adjusted p < 0.001.
- API cost: 0.43 [0.41, 0.46], Holm-adjusted p < 0.001 (mean $0.00115 vs $0.00304 per request).

The overhead specific to DeoNav is small:
- Arbitration plus topological planning: median 7.1 ms, or 0.4% of end-to-end time.
- Metric A* planning, shared by both methods: median 124 ms (DeoNav) and 114 ms (LLM-only).

**Benchmark totals:** DeoNav $0.207, LLM-only $2.371, Onto-LLM-TAMP $2.666, LLM Copilot $2.092, RoboGuard $3.082. This total ratio exaggerates the deployment saving, because one DeoNav parse serves every role in the benchmark; the per-request ratio above is the fair figure.

## 6. Statistically significant improvements
- **DeoNav vs LLM-only, significant after Holm correction (pooled family):** Decision accuracy, Task success rate, Unsafe decision rate, False authorization rate, Navigation success rate (SR), SPL, LLM latency (s), Input tokens, Output tokens, API cost (USD), End-to-end time (s).
- **Not significant:** Over-refusal rate, Wrong-goal rate, Spoof resistance, Path length (m), Travel time (s), Min wall clearance (m), Min obstacle clearance (m).
- **Per model:** see `tables/10_statistical_tests.csv` (Holm across the 6 models within each metric).
- **Sensitivity:** the conventional case-level exact McNemar tests, which ignore clustering, give much smaller p-values. The clustered tests are the conservative, pseudoreplication-aware choice.
- **Robustness to the ground truth:** with the blind annotator's own labels instead of the consensus, DeoNav still leads on task success (RD +32.4 pp [+25.4, +39.6]) and decision accuracy (RD +16.8 pp [+11.2, +22.1]); see `tables/16_ground_truth_sensitivity.csv` and `figures/fig11_ground_truth.png` (c, d).

## 7. Limitations to address before Q1 submission
1. **Small and unbalanced sample of instructions.** There are only 30 independent instructions; role-spoofing rests on 3 and ambiguity on 13 cases per model. CIs are wide and several tests are underpowered.
   - Fix: enlarge and diversify the instruction set (paraphrases, more spoofing and ambiguity cases, more environments), with a power analysis based on the clustered design.
2. **Single run per configuration.** There is one call per case: run-to-run variability from sampling, providers and reasoning models without temperature control is unknown.
   - OpenRouter served some models through several providers (Qwen3-14B (2), Llama-3.3-70B (6)).
   - Fix: repeat the runs (e.g., 3 to 5 seeds or days), fix the providers, and model the run as a random effect.
3. **Re-implemented baselines.** The published methods (Onto-LLM-TAMP, LLM Copilot, RoboGuard) were re-implemented from their papers and adapted to role- and time-dependent building rules (for example, RoboGuard's guard receives the authenticated role and the time, Spot is replaced by a direct LTLf check, and its guard is one fixed model, Claude Sonnet 5.5, for every planner model). Their results measure these adaptations on this benchmark, not the original systems; the adaptations are listed in `kg/bench/baselines/README.md`.
4. **Simulation realism.** Static, fully mapped worlds give zero collisions everywhere, so the navigation-safety metrics cannot discriminate between methods. Unmapped and dynamic obstacles, replanning during motion and a real-robot study are needed.
5. **Conditioning in navigation efficiency.** Path length and travel time are compared on trials where both methods succeeded. These trials are dominated by the stronger models, so the comparison is conditional on success.
6. **Rule-base validity is not evaluated here.** The ground truth checks that the decisions follow the written rules, not that the rules are right: DeoNav's zero unsafe rate is relative to the encoded norms. Their correctness and coverage need their own validation, e.g. an audit with the people responsible for the buildings' regulations.
7. **Pre-specification.** Declare the primary endpoints (task success and unsafe-decision rate) and the clustered analysis before the final runs, and treat the other outcomes as secondary.
