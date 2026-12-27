# S001.WS02 — Dataset/run schemas and inventoried-log adapter

Status: `Completed`

## Agent prompt

Implement versioned dataset-manifest and experiment-run schemas plus a read-only
adapter for the source formats frozen by WS01. Preserve source hashes, grouping,
units, coordinates, timing, calibration, lineage, quality flags, and the distinction
among measured, commanded, estimated, derived, and simulated values. Do not assess
scientific suitability, change raw bytes, or expand the WS01 inventory.

## Inputs and ownership

Depends on WS01. Inputs are `config/datasets/source_inventory.yaml`, dataset/run
templates, custody policy, and existing readers. Own
`config/schemas/dataset_manifest.schema.json`,
`config/schemas/experiment_run.schema.json`,
`config/datasets/existing_results.yaml`, `python/pidpendulum/data_contract.py`, and
`tests/data/test_dataset_contract.py`. The loader may read only inventory/manifest
paths and may not infer missing units, timing, calibration, or split roles.

## Required behavior

- Support measured, derived, simulated, and combined evidence explicitly.
- Represent related-record groups and fit/development/validation/holdout roles.
- Preserve source/derivation hashes and code/configuration revision lineage.
- Reject PII and personal absolute paths.
- Represent missing/invalid intervals and annotation provenance without rewriting
  samples.
- Emit a manifest entry or explicit exclusion for every WS01 source.
- Mark run-record fields as deterministic or observational. Deterministic fields
  include scenario/config/code identity, seed, precision class, requested timing,
  output content hashes, semantic results, and validation/decision outcomes.
  Observational fields include wall-clock timestamps, elapsed host timing, local
  output path, host utilization, and other environment observations.

## Verification and acceptance

Tests must accept one measured and one simulated example. They must reject duplicate
group membership across splits, changed hashes, unresolved derivation sources,
unknown units/roles/classes, missing required lineage, and prohibited paths.

Run from the repository root:

```sh
pixi run python -m pytest -q tests/data/test_dataset_contract.py
pixi run check
```

Acceptance is binary when schemas validate every included manifest/run, all negative
cases fail for their named reason, adapter output hashes are deterministic, and raw
source hashes remain unchanged.

## Handoff and nonclaims

Handoff includes schemas, adapter, manifest, commands, excluded/unsupported formats,
and confirmation that no untouched physical holdout was created. Schema validity
does not prove sensor quality, independence, representativeness, or model accuracy.
