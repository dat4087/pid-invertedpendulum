# S002.WS04 — Coverage and qualification decision

Status: `Completed`

## Agent prompt

Apply the frozen protocol to WS03's immutable audit/window artifact. Compute
coverage and quality by related group, regime, output, horizon, direction, action
bin, voltage condition, sensor validity, and calibration status. Issue only outcomes
permitted by the protocol. Do not change thresholds, annotations, exclusions, or
split groups after viewing results.

## Ownership

- Depends on WS03.
- May modify `config/datasets/s002_qualification_summary.yaml`,
  `python/pidpendulum/dataset_qualification/coverage.py`,
  `tests/data/test_dataset_coverage.py`, and
  `docs/data/S002_COVERAGE_REPORT.md`.
- May read but not change protocol, windows, S001 inputs, or raw sources. WS05 owns
  final disposition and experiment planning.

## Required behavior

Report sample/window counts and independent-group counts separately. Every decision
includes actual value, threshold, pass/fail, source groups, and limitation code.
Emit an exact tuple of regime, outputs, horizon, voltage scope, action/direction
scope, calibration scope, and validation availability. Aggregate success is
forbidden if a required component fails.

## Required tests

```sh
pixi run python -m pytest -q tests/data/test_dataset_coverage.py
pixi run check
```

Mutation tests reject sample count substituted for group count, group leakage,
assumed-as-measured voltage, absent calibration treated as calibrated, missing
direction/action bins, threshold-edge errors, and widened aggregate claims.

## Acceptance and handoff

Every regime/output/horizon has exactly one `qualified`, `reduced`, or `failed`
decision with arithmetic evidence. Existing groups are deterministically
fit/development/validation/excluded, never holdout, with no group spanning roles.
YAML and report agree; negative evidence remains visible. Threshold passage does not
prove identifiability or neural improvement. Handoff lists failures and exact
restricted passing tuples; WS05 may not reinterpret them.

## Completion evidence

- Evaluated five exact regime/plant scopes, two horizons, and six output coordinates
  as 60 protocol-valid decision tuples.
- Found no qualified or reduced passing tuple; unavailable evidence was failed, not
  inferred from initial samples or unrelated repository configuration.
- Assigned every existing related group exactly one deterministic
  fit/development/validation/excluded role; none is holdout.
- Retained arithmetic group, window, direction, action, voltage, timing,
  missingness, calibration, causal-input, and validation evidence with every tuple.
- Added maintained adverse tests and documented conclusions and nonclaims in
  `docs/data/S002_COVERAGE_REPORT.md`.

### Revision 2 replay

WS04 was completely regenerated after the WS03 corrective replay. Full-sequence
battery provenance and exact missingness are now arithmetic evidence rather than
unavailable gates. Raw detached/restrained motor evidence passes both recovered
gates, but all 60 tuples remain failed because the independent-group and
physical-parameter-binding gates still fail; calibration and attached-regime gaps
also remain.

