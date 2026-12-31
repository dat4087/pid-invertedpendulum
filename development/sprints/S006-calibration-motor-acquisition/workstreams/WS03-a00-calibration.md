# S006.WS03 — A00 calibration and physical-profile foundation

Status: `Blocked`

Software-only tooling and tests are complete. Producing the immutable A00 bundle
and complete profile-v1 files is blocked on a separately authorized manual session
and any separately authorized powered motor-reference procedure.

## Agent prompt

Implement the reviewed A00 measurement tooling, validate it without hardware, then
pause before each named manual session or powered procedure for explicit attended
authorization. One authorization may cover the enumerated unpowered measurements in
one named manual session; it never carries into a powered procedure.
Record all repetitions, failures, and uncertainty; never infer a missing binding or
edit raw observations. Produce and freeze calibration-profile-v1 and
physical-parameter-profile-v1 only if their reviewed gates pass.

## Objective

Create authoritative identities for encoder scale/direction, pendulum ADC mapping
and dead zone, geometry/inertia inputs, free decay, and motor measurements required
before A10.

## Prerequisites and authoritative inputs

- Depends on WS02 `Pass`.
- Frozen WS01 contracts and exact A00 definition in the S002 gap matrix.
- Existing empirical documentation is contextual only; new profiles bind only data
  acquired or explicitly reverified under A00.

## Ownership

- May modify exactly: `python/pidpendulum/s006_calibration.py`,
  `tests/data/test_s006_calibration.py`,
  `config/calibration/s006_calibration_profile_v1.yaml`,
  `config/physical_parameters/s006_physical_parameter_profile_v1.yaml`, and new raw
  bundle `results/s002-acquisition/calibration-profile-v1/`.
- May read but not change: legacy raw results and frozen S002 artifacts.
- Shared Pixi/status/report files belong to WS06.

## Deliverables

- output-disabled tooling/preflight and operator instructions;
- immutable A00 observations and manifest;
- three repetitions per required direction/reference order and initial angle;
- validated, hashed calibration profile v1 and physical profile v1;
- compact report of residuals, uncertainty, exclusions, failures, and unavailable
  fields.

## Implementation constraints

Motor battery remains disconnected except for a separately authorized bounded
motor measurement. Mechanism restraint/manual control, fuse, cutoff, runtime
safety, and zero-output shutdown remain applicable. Calibration never interpolates
the ADC dead zone. Store raw counts and references, randomization seed/order,
methods, units, timestamps, anonymous hardware identity, repository commit, and
tool hashes.

The base profile records the pendulum's shaft-to-sensor reference, but does not
assume that reference survives removal. Tooling must issue a new calibration-instance
identity after reattachment and bind its measured hanging-angle reference count and
offset to subsequent bundles.

## Required tests and verification

```sh
pixi run python -m pytest -q tests/data/test_s006_contracts.py tests/data/test_s006_calibration.py
pixi run check
```

## Acceptance criteria

- Every field validates with a value or explicit unavailable status plus unit,
  method, provenance, uncertainty, and hardware identity; every protocol-required
  field has a value before A10 may proceed.
- All required repetitions and both directions are present; dead-zone/exclusion
  intervals and repeated residuals are reported.
- Declared derived profile fields regenerate deterministically from retained
  observations; faithfully recorded timestamps/manual observations remain immutable
  inputs rather than purportedly regenerated output. Manual transcription uses
  dual-entry verification.
- Any failed required field blocks A10 rather than receiving a default.

## Non-goals and nonclaims

No A10 run, fitted v2 parameters, validation/holdout, or full dynamics claim.

## Review requirement

Self-review; WS06 integrates evidence and WS07 independently reviews custody.

## Handoff

Provide profile IDs/hashes, raw bundle hash, procedures executed, deviations,
uncertainties, and an explicit A10-ready or blocked result.
