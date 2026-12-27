# S001.WS08 — Physical dataset suitability and experiment-gap analysis

Status: `Planned`

## Agent prompt

Determine whether the manifest produced by WS01 contains suitable measured data for
learning and evaluating short-horizon model error during swing-up, capture, and
upright balance. Measure coverage and quality; do not infer suitability merely from
file count. Identify missing evidence and specify future physical experiments and
annotations, but do not operate hardware or relabel inspected data as an untouched
holdout.

## Objective, inputs, and ownership

Depends on WS01. Inputs are `config/datasets/existing_results.yaml`, its validated
records, calibration/configuration references, and the dataset policy. This
workstream owns `python/pidpendulum/dataset_suitability.py`,
`config/analysis/dataset_suitability.yaml`,
`tests/data/test_dataset_suitability.py`, and the S001 dataset-suitability report.
It may read but not modify raw results, split assignments, plant equations, or
controllers.

## Required analysis and deliverables

- Report sample and run counts, duration, sampling interval, missing/corrupt values,
  calibration identity, battery-voltage availability, and related-record groups.
- Report separate distributions for swing-up, capture transition, and upright
  balance; motor direction/duty; arm and pendulum angle/rate; bridge mode; sensor
  dead-zone/gap status; estimator validity; and run-to-run variation.
- State which quantities are measured, estimated, commanded, or simulated. Never
  present a commanded or estimated value as a direct measurement.
- Identify distribution gaps and data-quality limitations that could bias residual
  learning or make a metric unobservable.
- Produce a future experiment matrix with purpose, required signals, annotations,
  operating envelope, repetitions, grouping, and proposed untouched-holdout
  allocation. Hardware execution remains separately authorized.

Plots and aggregate tables must not overwrite or normalize raw files. Thresholds
used to define swing-up, capture, and balance regions must come from named maintained
configuration or be proposed for review before results are interpreted.

## Acceptance, review, and handoff

Every manifest record is either included in a named analysis group or excluded with
a recorded reason. Each of swing-up, capture, and balance receives an explicit
`suitable`, `limited`, or `insufficient` determination supported by counts,
coverage, and missing-signal evidence. The report must not claim a new untouched
physical holdout.

Run from the repository root:

```sh
pixi run python -m pytest -q tests/data/test_dataset_suitability.py
pixi run dataset-suitability
pixi run check
```

Independent review is required before the proposed split and future holdout plan are
frozen. Handoff includes the machine-readable summary, report, plots, exclusions,
gap-ranked experiment matrix, commands, and limitations.

Nonclaim: finding adequate state coverage does not prove that the signals identify
every missing physical effect or support a production controller.
