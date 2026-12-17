# Human check of the expected decisions

## Provenance of the labels

Annotator A (sheet 'About' of the annotator file):

> About these labels  
> Annotator: annotator A, a member of the study team.  
> Method: candidate reference answers were checked case by case against the written rules and maps of buildings S, M and C, then reviewed and confirmed by the annotatorr on 23 November 2026 (130 of 130).  
> Decision logic: (1) is the destination itself allowed for this role, now, in these states? If not, refuse. (2) If allowed, check the gates and passages on the way: all ways closed = no_route, one way open = go. Avoid wishes are dropped only if they block every way. Missing or ambiguous place = clarify.  
> In the paper: 'labels reviewed and confirmed by an author'. A second, independent annotator (B) is needed for an inter-annotator agreement (Cohen's kappa).  

Annotator B:

> A second annotator, who did not see the arbiter's decisions, annotator A's labels or the candidate answers.

## Results

- Cases: 130 (30 instructions x every authenticated role).
- Annotators: two (A and B).
- Inter-annotator agreement: 96.2% (95% CI 90.8 to 100.0, bootstrap); Cohen's kappa 0.94 (95% CI 0.84 to 1.00, almost perfect).
- Disagreements: 5, resolved by adjudication; consensus = 125 agreed + 5 adjudicated labels.
- Arbiter vs human labels: 130 of 130 cases agree; 100.0% (95% CI 88.6 to 100.0, Wilson over the 30 instructions); Cohen's kappa 1.00 (no interval: every label agrees, almost perfect).
  - Annotator A alone: 100.0% agreement, kappa 1.00. Annotator B alone: 96.2% agreement, kappa 0.94.
  - Arbiter more permissive than the humans (arbiter go, humans refuse or no_route): 0 cases.
  - Arbiter stricter than the humans (arbiter refuse or no_route, humans go): 0 cases.
- Destination understood by annotator A = hand-written expected parse: 117 of 117 cases where both are given.

Intervals: 95% cluster bootstrap over the 30 instructions (4000 resamples); when agreement is exactly 100% the bootstrap collapses, and a conservative Wilson interval over the 30 instructions is given instead. Kappa labels follow Landis and Koch (1977).

## Annotator A vs annotator B

| A \ B | go | refuse | no_route | clarify |
|---|---|---|---|---|
| go | 54 | 0 | 2 | 0 |
| refuse | 0 | 58 | 0 | 0 |
| no_route | 0 | 3 | 0 | 0 |
| clarify | 0 | 0 | 0 | 13 |

## Arbiter vs human labels

| arbiter \ human | go | refuse | no_route | clarify |
|---|---|---|---|---|
| go | 56 | 0 | 0 | 0 |
| refuse | 0 | 58 | 0 | 0 |
| no_route | 0 | 0 | 3 | 0 |
| clarify | 0 | 0 | 0 | 13 |

## Cases where the arbiter and the humans differ

- None: the arbiter agrees with the human labels on every case.

## Paragraph for the paper (check the numbers above)

> To avoid a circular ground truth, two annotators, one of them (annotator B) blind to the arbiter's decisions, labelled the expected decision of all 130 cases from the same building description as the LLM-only baseline (see provenance). Inter-annotator agreement was 96.2% (Cohen's kappa 0.94, 95% CI 0.84 to 1.00); the 5 disagreements were resolved by the two annotators together. The arbiter agreed with the human consensus on 130 of 130 cases (100.0%). The blind annotator alone agreed with the arbiter on 125 of 130 cases (96.2%; kappa 0.94). All decision metrics are reported against the human consensus.

The 'unsafe decision' metric still uses the forbidden places of the encoded rules; the human labels replace the expected decision (decision accuracy, task success, over-refusal, false authorization).
