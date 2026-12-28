# S002 qualification summary

Disposition: `DataInsufficient` (candidate pending WS06 independent review).

S002 froze the suitability rules before aggregate inspection, audited 401 immutable
physical sources in 23 related groups, derived reversible 5 ms and 100 ms windows,
recovered complete battery-sequence and exact missingness evidence, and evaluated 60
regime/output/horizon tuples. None qualified or passed with reduced scope.

The existing dataset is not worthless. Detached motor/arm evidence contains 525,243
one-step and 26,145 100 ms windows with bidirectional action breadth, 100% measured
voltage sequences, and 0% raw-contract missingness. It nevertheless represents only
four independent groups instead of five, has no source-specific physical-parameter
binding, and has no calibration identity. Restrained motor data has three groups.

Attached evidence is the larger limitation: only two groups yield 379 valid
one-step and ten 100 ms swing-up windows, with no qualifying capture or balance
windows. Existing inspected evidence also cannot serve as an untouched holdout.

The ranked successor plan freezes calibration/parameter identities and allocates 20
future performance groups: ten fit, two development, four validation, and four
untouched holdout. Fit/development precedes frozen validation and holdout phases.
Hardware execution and external archive mutation remain separately authorized.

Authoritative artifacts:

- protocol: `config/datasets/s002_qualification_protocol.yaml`;
- source/window audit: `config/datasets/s002_annotated_windows.yaml`;
- decisions: `config/datasets/s002_qualification_summary.yaml`;
- acquisition/custody plan: `config/experiments/s002_data_gap_matrix.yaml`;
- detailed reports: `docs/data/S002_SIGNAL_AUDIT.md`,
  `docs/data/S002_COVERAGE_REPORT.md`, and
  `docs/data/S002_EXPERIMENT_AND_HOLDOUT_PLAN.md`.

S003 may perform software-only pipeline work with synthetic fixtures, but physical
physics-plus-residual training, validation, capture/balance claims, and promotion
remain blocked until the acquisition plan's gates pass. WS06 must independently
review this integrated candidate before S002 completes.
