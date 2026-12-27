# S001.WS05 — Contract integration and interoperability smoke path

Status: `Blocked`

Current blocker: implementation and repository-wide checks pass, but the required
`git archive` clean-clone proof needs an exact candidate commit. Commit authority is
separately reserved by the sprint and has not yet been granted.

## Agent prompt

Integrate the frozen dataset/run and scalar rollout contracts into one hardware-free
command. Starting from a committed scenario and manifest, validate input, execute the
scalar simulator, emit/validate a run record, and compare declared outputs with the
reference. Do not add parallel execution, ML frameworks, training, physical-data
analysis, or hardware behavior.

## Inputs and ownership

Depends on WS02–WS04. Own
`config/experiments/model_learning_smoke.yaml`,
`python/pidpendulum/rollout/smoke.py`, `tests/rollout/test_smoke.py`,
`docs/development/S001_INTEROPERABILITY.md`, the `model-learning-smoke` Pixi task,
and generated output below `build/s001-model-learning-smoke/`. WS05 alone edits
shared `pixi.toml` for S001. It cannot change frozen schemas, fixtures, or tolerances.

## Clean-clone procedure

The acceptance test creates a temporary directory with `git archive` from the exact
candidate commit, extracts it, runs `pixi install`, and executes the smoke command.
The archive contains no ignored files, Git metadata, build products, physical data,
personal configuration, or DVC cache. Network use for dependency installation must
be separately authorized or satisfied from a declared existing package cache.

## Required behavior

The run record includes the WS02 deterministic/observational classification. Two
runs compare exactly the deterministic field set; timestamps, elapsed host timing,
local paths, and resource observations may differ. The canonical generated record is
`build/s001-model-learning-smoke/run-record.yaml`.

## Verification and acceptance

Tests cover success plus missing manifest, changed hash, invalid units/numerics,
simulator failure, output-schema failure, undeclared simulator/configuration
substitution, and reference-decision mismatch. Failures return nonzero and never
emit favorable success.

Run from repository root:

```sh
pixi run model-learning-smoke
pixi run python -m pytest -q tests/rollout/test_smoke.py
pixi run check
```

Acceptance is binary when all commands pass in the exact `git archive` procedure and
two executions have equal deterministic fields and reference decisions.

## Handoff and nonclaims

Handoff includes command, scenario, run record, tests, exact frozen-input hashes,
archive reproduction command, and limitations. This proves interoperability only.
