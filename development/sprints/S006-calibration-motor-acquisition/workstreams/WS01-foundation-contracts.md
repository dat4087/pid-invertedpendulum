# S006.WS01 — Acquisition foundation contracts

Status: `Planned`

## Agent prompt

Turn the reviewed S002-A00/A10 plan into exact, testable repository contracts. Define
versioned schemas and candidate specifications for calibration profiles, physical
parameter profiles, acquisition manifests, group allocation, recipes, and derived
lineage. Reuse compatible repository contracts and document every extension. Do not
collect data, operate hardware, fit parameters, inspect future outcomes, or weaken
S002 thresholds. Before any physical outcome is observed, freeze the complete
profile-v2 fitting/evaluation protocol described below. Stop if an existing runtime
cannot provide a required measured field without a safety or hardware-interface
change.

## Objective

Freeze the meaning, paths, validation rules, and test fixtures that WS03–WS06 will
consume before implementation or physical outcomes can influence them.

## Prerequisites and authoritative inputs

- Depends on completed S002 and its independent final review.
- Frozen inputs: `config/experiments/s002_data_gap_matrix.yaml`,
  `config/datasets/s002_qualification_protocol.yaml`, and applicable policies.
- Read existing schemas, runtime logs, recipes, and tests; do not silently change
  actuator, estimator, safety, or dataset semantics.

## Ownership

- May modify exactly:
  `config/schemas/s006_calibration_profile.schema.json`,
  `config/schemas/s006_physical_parameter_profile.schema.json`,
  `config/schemas/s006_acquisition_manifest.schema.json`,
  `config/schemas/s006_acquisition_plan.schema.json`,
  `config/experiments/s006_a00_a10.yaml`,
  `docs/data/S006_ACQUISITION_CONTRACT.md`, and
  `tests/data/test_s006_contracts.py`.
- May read but not change: raw `results/`, frozen S001/S002 artifacts, controller
  configurations, and runtime implementation.
- Registry, sprint status, Pixi tasks, and final reports belong to WS06.

## Deliverables

| Deliverable | Required content |
| --- | --- |
| Schemas | Calibration, physical parameters, acquisition bundle/manifest, recipe, allocation, lineage |
| Candidate specs | Exact A00 methods; six preassigned A10 group IDs/roles; seeded block-generation rule |
| Fixtures/tests | Valid minimum documents and mutations for missing identities, units, provenance, uncertainty, signals, hashes, and split leakage |
| Contract document | Field meanings, units, conventions, lifecycle, commands, and failure behavior |
| Fitting/evaluation protocol | Exact model revision/equations; parameter vector and lumped effects; preprocessing/exclusions; loss/weights; bounds, optimizer and seeds; uncertainty and identifiability tests; fit/development separation; prediction metrics; numeric candidate-adequacy rule |

## Implementation constraints

Use anonymous hardware IDs and repository-relative paths. Every measured versus
derived field is explicit. Unknown values are explicit unavailable records, never
invented defaults. Profile revisions are immutable identities. Seeds determine
order but never suppress failed actions. Hashes bind specs, code/binary, profiles,
and raw bytes. Preserve the S002 200 Hz, timing, missingness, voltage, grouping,
lineage, and no-interpolation rules.

The contracts must represent pendulum detach/reattach events and calibration
instances separately from acquisition groups. Freeze this mechanical schedule:
detached phases for group IDs 01–06, one attachment and new calibration instance,
then restrained phases for the matching IDs 01–06. Require a referenced
hanging-angle count check before and after every configuration change. Every
reattachment creates a new calibration-instance ID, even if the count matches.
Randomize direction, duty, and bridge actions within each configuration block.

Each phase starts only after at least 10 seconds of commanded zero output, with
absolute arm rate below `0.05 rad/s` throughout the final 2 seconds, followed by an
estimator/runtime reset and binding of the group's predeclared seed. An interruption
ends the attempt. Calibration drift outside the frozen repeatability bound ends all
later phases in that block until a new calibration instance is recorded; prior raw
phases remain immutable. A logical group is indivisible and complete only when both
matching phases pass custody checks.

WS01 must place exact runnable commands and exact generated/output paths in
`config/experiments/s006_a00_a10.yaml` and
`docs/data/S006_ACQUISITION_CONTRACT.md`. WS02 reviews those resolved commands.
Downstream workstreams consume them and may not substitute conversational commands.

## Required tests and verification

```sh
pixi run python -m pytest -q config/tests tests/data
pixi run check-docs
```

## Acceptance criteria

- All candidate specs validate and every required adverse mutation fails.
- Five fit and one development IDs are fixed before outcomes exist.
- The entire fit/evaluation protocol and numeric candidate-adequacy rule are fixed
  before outcomes exist; only choices explicitly enumerated as development-group
  decisions may consult that group.
- A reader can distinguish measured, manually entered, derived, fitted, unavailable,
  invalid, and excluded fields mechanically.
- A reader can trace each attached/restrained sample to the calibration instance
  established after its most recent reattachment.
- No hardware, result bundle, fitted value, or holdout outcome is created/read.

## Non-goals and nonclaims

No acquisition tooling, hardware execution, parameter fit, qualification, or model
promotion.

## Review requirement

Self-review followed by independent WS02 freeze review.

## Handoff

Provide paths, hashes, commands, unresolved runtime-field gaps, and an exact list of
interfaces frozen for WS03–WS06.
