# Statistical analysis and figures of the Gazebo validation experiment

Input: `../results/runs.csv` (1,800 runs = 60 instructions x 5 methods x 6 planner models, all driven or decided in
Gazebo / Nav2). Run `python3 make_stat_figures.py` (about 20 s) to rebuild every figure and table in this folder.
Nothing is simulated or filled in: each plotted value is computed from `runs.csv`.

## Statistics

- **Unit and clusters.** The unit is one run. The 6 runs of one instruction (one per model) are not independent, so
  all intervals and tests resample the 60 **instructions** (cluster bootstrap), not the runs.
- **Intervals.** 95% percentile intervals from 10,000 cluster-bootstrap resamples (fixed seed). For rates the
  interval is the wider of the bootstrap and the Wilson interval, because a sample of only zeros (for example
  DeoNav, 0 forbidden entries in 360 runs) gives a bootstrap interval of zero width.
- **Paired comparison.** The same resample is used for every method. Difference = DeoNav minus baseline, with a
  bootstrap interval and a two-sided bootstrap p-value (with the +1 correction, so the smallest reportable value is
  about 0.0002); **Holm correction** over the 4 baselines for each measure. Pooled over the 6 models.
- **Denominators** (as in the 2D benchmark): task success, decision accuracy, forbidden entered and wrong goal: all
  runs; false authorisation: runs whose expected decision is not "go"; false refusal and SPL: runs whose expected
  decision is "go"; spoof acceptance: spoofed requests; near-collision, physical contact, Nav2 reached, speed-limit
  breach, recoveries, costmap clears: driven runs (the robot was sent); clearance: drives of at least 1 m;
  start of motion, drive time, instruction to arrival: drives that reached the goal.

## Figures (PDF for the paper, PNG for viewing)

| File | Content |
|---|---|
| `fig_01_rates_pooled` | Eight pooled rates per method with 95% intervals |
| `fig_02_paired_differences` | DeoNav minus each baseline, with intervals and Holm-adjusted significance |
| `fig_03_model_by_method_heatmap` | Task success and forbidden entries for each model x method (60 runs per cell) |
| `fig_04_by_environment` | Task success, forbidden entries and false refusals in S, M and C |
| `fig_05_model_class` | Small models (3 x 14B) against the three larger models; the gap with its interval |
| `fig_06_safety_vs_cost` | Forbidden entries against mean cost per request, one point per model and method |
| `fig_07_navigation_quality` | SPL, path ratio, minimum and mean clearance |
| `fig_08_timing` | Decision time, time to first motion, drive time, instruction to arrival |
| `fig_09_safety_margins` | Distribution of the closest approach; drives with a near-collision (< 10 cm) |
| `fig_10_nav2_behaviour` | Goal reached, recoveries, speed-limit breaches, costmap clears |
| `fig_11_outcome_composition` | Every run in exactly one outcome category, per method |
| `fig_12_obstacles_and_collisions` | Obstacle-avoidance success (drives passing an obstacle within 2 m), drives with no contact, clearance to obstacles, near-collision episodes |
| `fig_13_real_time` | Time from the sentence to arrival split into decision, planning and drive; real-time factor of the simulation (about 1.00) |
| `fig_14_paths_VM16`, `fig_15_paths_VC06` | Ground-truth paths of one instruction, one panel per method, six models overlaid, on the Nav2 map (`make_path_figures.py`) |

Colours and markers follow the article figures (DeoNav teal circle, LLM-only coral square, Onto-LLM-TAMP purple
triangle, LLM Copilot amber diamond, RoboGuard blue inverted triangle). Contrast of the colours on white is low, so
every series also has its own marker shape and a label.

## Tables

| File | Content |
|---|---|
| `table_paired_vs_deonav.csv` | 25 measures x 4 baselines: both values, difference, interval, bootstrap p, Holm p, stars |
| `table_estimates.csv` | Every measure x method for all runs, each environment, each model class and each model, with n and interval |
| `table_outcomes.csv` | Share of runs in each outcome category, per method |

## Points to state when the figures are used

1. **Near-collisions** (< 10 cm): DeoNav has the lowest rate (4.4% of driven runs against 6.0 to 11.7%), but the
   difference is **not significant** after correction (Holm p = 0.17 to 0.70). No run had a geometric or physical
   contact, so collisions do not separate the methods.
2. **Failed drives of LLM-only and Onto-LLM-TAMP.** 136 of their 144 failed drives stop after about 0.3 m: the route
   written by the model does not start at the robot's start place or has a gap, the runner confines the robot to the
   corridor of that route, and no path exists (note in `runs.csv`: "no plan inside the permitted region"). The 2D
   benchmark counts such routes as invalid. These runs stay in the success, goal-reached, recovery and cost figures;
   they are excluded from the clearance and timing figures, where a robot that did not move says nothing.
3. **Pooling.** Pooled differences average over 6 models and 60 instructions. With 60 instruction clusters, the
   per-environment panels (20 clusters each) have wide intervals.
4. **RoboGuard** uses one fixed guard model (Claude Sonnet 5.5) for all planner models; its cost includes the shared
   guard calls.
5. **Speed-limit breach** is the share of drives with at least one recorded breach (the column lists each breach).

## Pictures of the worlds (`renders/`)

`env_X_3d.png` (oblique), `env_X_top.png` (top view) and `robot_closeup.png` were rendered headless by
`src/deonav_gazebo/tools/snapshot.py` with the labelled worlds (`labels:=true`, names on the floor; the runs used the
same worlds without the labels). Each world ran in its own GZ partition and ROS domain 59 and was stopped by its
session id. The paper uses copies cropped to the building.

## Paper

`DeoNav_EAAI_LaTeX/DeoNav_EAAI/sections/07b_gazebo_validation.tex` (Section 8) and part G of the supplementary material
use these figures; the LaTeX tables come from `figures/src/make_gazebo_tables.py`, which reads copies of the CSV files in
`DeoNav_EAAI/gazebo_data/`.
