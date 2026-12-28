# S002.WS05 — Gap-ranked experiments, holdout plan, and integration

Status: `Planned`

## Agent prompt

Integrate the frozen protocol, WS03 evidence, and WS04 decisions without changing
them. Map every failed threshold to ranked physical acquisitions with exact signals,
coverage, repetitions, grouping, calibration, stopping rules, and safety
prerequisites. Define when new groups enter untouched holdout custody. Emit the
single S002 disposition.

## Ownership

- Depends on WS04.
- May modify `config/experiments/s002_data_gap_matrix.yaml`,
  `docs/data/S002_EXPERIMENT_AND_HOLDOUT_PLAN.md`,
  `docs/data/S002_QUALIFICATION_SUMMARY.md`,
  `tests/data/test_s002_integration.py`, `pixi.toml`, and S002 status/summary files.
- May not modify protocol, audit/windows, qualification arithmetic, raw data,
  controller/runtime code, or S001 artifacts.

## Required plan fields

Every acquisition names the failed gate it closes, measured signals,
calibration/configuration identities, operating envelope, independent-group and
repetition counts, randomized order where applicable, acceptance/stopping rule,
abort/safety prerequisites, estimated duration, output bundle/manifest path, and
priority. Planning does not authorize hardware execution.

The holdout plan allocates only future groups before outcomes are inspected, keeps
entire acquisitions together, gives exact role counts/fractions, names a custodian,
forbids outcome access until a candidate is frozen, and defines contamination and
replacement handling.

## Required tests

```sh
pixi run s002-qualification
pixi run python -m pytest -q tests/data/test_s002_integration.py
pixi run check
```

Tests require every failed gate to map to an experiment, reject unsupported scope
broadening and existing-data holdouts, and reproduce the summary byte-for-byte.

## Acceptance and handoff

Emit exactly `DatasetQualified`, `QualifiedForReducedRegimes`, or
`DataInsufficient` according to WS04. Handoff includes commands, hashes,
restrictions, acquisitions, holdout custody, and exact S003 entry scope. WS06
independently reviews the integrated candidate.

