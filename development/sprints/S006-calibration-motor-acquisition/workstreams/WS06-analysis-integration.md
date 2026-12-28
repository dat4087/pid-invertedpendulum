# S006.WS06 — Analysis, profile-v2 fit, and sprint integration

Status: `Planned`

## Agent prompt

Validate and derive evidence from WS03/WS05 without changing raw bytes. Apply the
frozen S002 gates per group and in aggregate, fit only the predeclared identifiable
motor/arm profile-v2 parameterization using fit groups, use the development group
only for permitted method decisions, and preserve negative results. Integrate Pixi,
status, reports, and the successor recommendation. Do not tune thresholds to pass,
inspect future holdouts, or claim pendulum/capture/balance qualification.

## Objective

Determine reproducibly whether the motor/arm foundation is ready for A11 and later
attached-dynamics acquisition.

## Prerequisites and authoritative inputs

- Depends on WS05 handoff, including incomplete/failed attempts.
- Frozen WS01 contracts, WS02 review, WS03 profiles, WS04 plan, WS05 raw hashes, and
  S002 qualification rules.

## Ownership

- May modify exactly: `python/pidpendulum/s006_analysis.py`,
  `tests/data/test_s006_analysis.py`,
  `config/physical_parameters/s006_physical_parameter_profile_v2.yaml`,
  `config/datasets/s006_motor_arm.yaml`, `docs/data/S006_MOTOR_ARM_REPORT.md`,
  `pixi.toml`, S006 `README.md`/`Sprint.yaml`, `development/sprints/Registry.yaml`,
  and `development/sprints/PHYSICS_PLUS_RESIDUAL_ROADMAP.md`.
- May create derived outputs under a WS01-declared ignored results path.
- May read but never modify WS03/WS05 raw bundles.

## Deliverables

- raw immutability audit and deterministic derived manifest with record lineage;
- per-group timing, missingness, signal, action, voltage, and identity results;
- predeclared profile-v2 fit with uncertainty/identifiability evidence and exact
  fit-group hashes;
- development-group comparison, limitations, and final sprint disposition;
- one command that regenerates S006 evidence and focused tests.

## Implementation constraints

Fit and development evidence stay separate. Aggregate results never conceal a
failed group/bin/direction/scope. Parameters not identifiable under the frozen
model remain unavailable or explicitly lumped; they are not assigned plausible
values. All code and tests carry purpose, units/timing, failure behavior, and
comments for non-obvious scientific choices.

Analyze battery voltage as a measured causal input and audit every frozen scheduler
decision. Report coverage and residuals by voltage stratum, elapsed-time position,
mechanical batch, logical group, direction, duty, and bridge mode. Use
batch-clustered uncertainty where applicable and never describe the two physical
batches as six independent environmental sessions.

## Required tests and verification

```sh
pixi run s006-qualification
pixi run check
```

The first task is created by WS06 and must validate identities, regenerate derived
evidence/profile/report, and run focused S006 tests.

## Acceptance criteria

- Raw hashes before/after derivation are identical and every derived record/window
  maps to source group/hash and record/time bounds.
- Reports reproduce exactly for deterministic fields and agree with machine-readable
  decisions.
- Every sprint gate receives pass/fail/unavailable evidence; failed evidence remains
  visible.
- Profile-v2 uses exactly the WS01/WS02-frozen parameterization, preprocessing, loss,
  bounds, seeds, uncertainty/identifiability method, metrics, and decision rule.
- Final disposition is exactly one allowed README disposition, with an enumerated
  successor action and no widened S003 claim.
- Focused and full repository checks pass.

## Non-goals and nonclaims

No validation/holdout release, neural training, attached-pendulum qualification,
controller tuning, or promotion.

## Review requirement

Self-review followed by independent WS07 review of an exact committed candidate.

## Handoff

Provide identities/hashes, commands, disposition, supported/unsupported parameter
claims, remaining data gaps, and exact scope permitted for the successor.
