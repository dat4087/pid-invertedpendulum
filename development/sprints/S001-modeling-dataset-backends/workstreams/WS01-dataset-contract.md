# S001.WS01 — Dataset contract and existing-log adapter

Status: `Planned`

## Agent prompt

Define versioned dataset-manifest and experiment-run schemas, validation, and an
adapter that inventories tracked files below `results/` without changing raw bytes.
Exclude animation media and build artifacts, and record the exact inventory and Git
or diff identity before classification. Classify split roles from actual prior use;
do not label an inspected performance run an untouched holdout. Preserve each
record's source and transformation history, coordinates, units, calibration,
data-quality flags, and privacy classification. Do not analyze model performance,
change telemetry producers, or install dependencies.

## Objective, inputs, and ownership

Inputs are `docs/development/DATASET_CUSTODY_AND_HOLDOUT_POLICY.md`,
`docs/templates/DATASET_MANIFEST_TEMPLATE.yaml`,
`docs/templates/EXPERIMENT_RUN_RECORD_TEMPLATE.yaml`, tracked files below
`results/`, and the readers that currently consume those files. This workstream
owns `config/schemas/dataset_manifest.schema.json`,
`config/schemas/experiment_run.schema.json`,
`config/datasets/existing_results.yaml`, `python/pidpendulum/data_contract.py`, and
`tests/data/`. Its loader may read only paths explicitly named by a manifest. It may
not modify raw logs, simulator dynamics, controllers, or the rollout contract.

## Deliverables and constraints

- JSON schemas matching the policy and templates
- Existing-log inventory/adapter with source hashes and source descriptions that
  contain no personal names, account names, or personal absolute paths
- Explicit fit/development/validation assignments and notes describing any prior
  use that prevents a record from being an untouched holdout
- Validation that rejects a related-data group appearing in multiple splits and a
  derived record whose named source cannot be resolved
- Documentation and tests for missing fields, PII/path rejection, and immutability
- Annotation fields that distinguish measured, commanded, estimated, derived, and
  simulated values and identify swing-up, capture, balance, sensor-invalid, and
  unclassified intervals without altering raw samples

The schema must distinguish physical measurements, data derived from measurements,
fully simulated data, and data combining measurement with simulation. Large
raw data remains ignored/external; no absolute personal paths enter manifests.

## Acceptance, review, and handoff

Tests must accept at least one valid manifest and run record for both measured and
simulated data. They must reject duplicate split membership, a changed source hash,
an unknown role/class, missing source history, and a personal absolute path.

Run from the repository root:

```sh
pixi run python -m pytest -q tests/data/test_dataset_manifest.py tests/data/test_experiment_run.py
pixi run check
```

Dataset split freeze requires independent review. Handoff includes schemas,
adapter, manifest, commands, limitations, and
confirmation that no new physical holdout was claimed.

Nonclaims: schema validity does not prove sensor quality, independence, model
accuracy, or representativeness.
