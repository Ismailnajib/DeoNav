# Human ground truth for the expected decisions

Before this check, the expected decision of each case was computed by the arbiter itself (`run.gold_decision`), the
same component that DeoNav uses, so the decision metrics were circular. This folder replaced that reference with the
labels of two human annotators. `metrics.py` uses them as ground truth: it reads the column `human_decision` of
`results/gold_review.csv`.

All commands run from `kg/bench`.

## Status (24 November 2026): done

| Step | Result |
| --- | --- |
| Annotator A: a member of the study team, who reviewed candidate answers case by case (provenance in the sheet *About* of `annotator_A/annotator_A.xlsx`) | 130 / 130 cases |
| Annotator B: a second annotator, who labelled blind: B did not see the arbiter's decisions, A's labels or the candidate answers | 130 / 130 cases |
| Agreement A vs B | 125 / 130 (96.2%, 95% CI 90.8% to 100%), Cohen's kappa 0.94 (95% CI 0.84 to 1.00) |
| Adjudication: A and B resolved the 5 disagreements together from the rule text (`adjudication.xlsx`, column `adjudication_note`) | S06 Staff and C01 TrainedOperator: go; C09 Staff, TrainedOperator and Admin: no_route |
| Arbiter vs the human consensus (the ground truth) | 130 / 130 (95% Wilson CI over the instructions 88.6% to 100%) |
| Arbiter vs annotator B alone | 125 / 130, Cohen's kappa 0.94 |
| Consensus applied to `results/gold_review.csv` | yes, labels identical to the arbiter's, so `all_results.csv` is unchanged (`metrics.py --all` not needed) |
| With B's labels alone (table 16) | DeoNav still improves task success by +32.4 points (95% CI +25.4 to +39.6) and decision accuracy by +16.8 points (95% CI +11.2 to +22.1) |

The notebook (tables `15_ground_truth_human_check.csv` and `16_ground_truth_sensitivity.csv`, figure
`fig11_ground_truth`), `scientific_report.md` and the PDF report (Sections 6, 8 and 10, Figure 14) were regenerated
with `./report_tools/finalize_ground_truth.sh`. The limitation of a circular ground truth is removed from both reports.
The output of the last run is in `apply.log`.

## Files (paths relative to `DeoNav-Data/human_annotations/`)

| File | Content |
| --- | --- |
| `annotator_A/annotator_A.xlsx` | annotator A's filled workbook (sheets *Annotate*, *About*); 130 / 130 cases |
| `annotator_A/annotator_A_kit_copy.xlsx` | a second copy of A's workbook (not byte-identical to the one above), kept for completeness |
| `annotator_B/annotator_B.xlsx` | annotator B's filled workbook (sheets *Read me*, *Annotate*, *Building S/M/C*, *Map S/M/C*); 130 / 130 cases. The *Read me* sheet holds the annotation guidelines |
| `guidelines/maps/` | the building maps given to the annotators |
| `reference_answers/ai_reference_answers.xlsx` | the candidate answers that annotator A reviewed. **Never send it to an annotator.** |
| `adjudication/adjudication.xlsx` | the 5 cases where A and B disagree, with the column `final_decision` |
| `adjudication/consensus.csv` | per case: A's label, B's label, the final human decision and its source |
| `adjudication/annotation_report.md` | all agreement numbers and a paragraph for the paper |
| `adjudication/arbiter_vs_human.csv` | every case where the arbiter and the human ground truth differ (header only: there is none) |
| `adjudication/apply.log` | output of the run that applied the consensus |
| `backup_before_human_gold/` | `gold_review.csv`, `all_results.csv` and `metrics_*.csv` as they were before any human label |

The consensus is stored in the column `human_decision` of `../benchmark_2d/gold_review.csv`.
The code (`analyze_annotations.py`, `make_annotation_kit.py`) is in `kg/bench/annotation/`.

## How the analysis works

    cd kg/bench && python3 annotation/analyze_annotations.py --independent B --note-b "..."

The script follows these steps:

1. It reads both returned workbooks and computes the agreement and Cohen's kappa. The 95% CIs come from a cluster
   bootstrap over the 30 instructions; when agreement is 100%, a Wilson interval over the instructions is used.
2. If A and B disagree, it writes `adjudication.xlsx` and stops. It never overwrites an existing adjudication file.
3. Once `final_decision` is filled, it writes `consensus.csv`, `annotation_report.md` and `arbiter_vs_human.csv`.
4. With `--apply`, it also does the following:
   - it first copies `results/gold_review.csv`, `all_results.csv` and `metrics_*.csv` into `backup_before_human_gold/`,
     once;
   - it then writes the consensus into the column `human_decision` of `results/gold_review.csv`;
   - it tells you whether `metrics.py --all` is needed, which is the case only if a label differs from the arbiter.

**Notes:**

- `metrics.py` re-times the arbiter and the planner, so those millisecond values change slightly when it is re-run.
- The `unsafe` metric still uses the forbidden places of the encoded rules. The human labels change the expected
  decision, which affects decision accuracy, task success, over-refusal and false authorization.
- `gold_by_arbiter` in `all_results.csv` keeps the arbiter's decision for comparison.

Rebuild a blank kit with `python3 annotation/make_annotation_kit.py`. Existing workbooks are kept unless you
add `--force`, because they may hold an annotator's answers.

**Note:** in the original working folder a copy of B's filled workbook also sat in a "blank kit" folder; only one copy is kept here. A blank kit for an outside annotator was not kept in the repository.
