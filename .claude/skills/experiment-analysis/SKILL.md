---
name: experiment-analysis
description: Designs and checks the analysis of experimental results so conclusions hold up — data splits and leakage, independence of samples, baselines, ablations, uncertainty and statistical claims. Use when analysing experiment, benchmark or field-test results, choosing metrics or thresholds, splitting train/calibration/test data, running ablations, computing confidence intervals or significance, or deciding what a result does and does not show.
---

# Experiment analysis

## Before looking at results

- **Write down the plan before running the analysis**: the question, the
  metric, the comparison and the decision rule. If the test set has already
  been looked at, the write-up says so.
- **Split by independent units**: runs, episodes, sequences, scenes or subjects,
  never individual samples. Consecutive frames or scans of one run are
  near-duplicates, so splitting them across train and test leaks.
- **Use the test set once**, after every choice is frozen: features,
  thresholds, hyperparameters, normalisation.

## Checks

```
- [ ] Unit of independence identified; n counted in those units, not in samples
- [ ] No test data used for any choice (thresholds, early stopping, feature selection, normalisation statistics)
- [ ] Baselines given the same tuning budget and data as the proposed method
- [ ] Ground truth: how it was produced, its own error, and whether that error is close to the effect measured
- [ ] Percentages: denominator not diluted by cases that could never fail; also report the rate on the relevant subset
- [ ] Uncertainty over independent units; with few runs, report every run, not only the mean
- [ ] Ablations remove one component at a time; differences within noise are called that
- [ ] Confounders checked: does the effect track position, direction, lighting, operator or time?
- [ ] Negative results reported, with the mechanism if found
```

## Few runs, small n

- **Show every run**, plus bootstrap or exact intervals, rather than a lone
  p-value.
- **Two methods on the same runs are a paired comparison.** Analyse the
  per-run differences.
- **A quantile or conformal guarantee holds over the exchangeable unit.** With
  n units, the tightest honest miscoverage is 1/(n+1).
- **AUC measures ranking across the whole distribution, but a deployed
  threshold is decided by the tail.** Report both.

## Conclusion

1. **State the result with its scope:** what was measured, on what, n, the
   effect with its uncertainty, and the scope it does not cover.
2. **Then run the brutal-review skill** before presenting it.
