# S001.WS02 — Scalar reference rollout and contract freeze

Status: `Planned`

## Agent prompt

Freeze the existing non-batched Python simulation behavior into reviewable input
and expected-output fixtures and tests for discrete outcomes. Cover canonical state
order, SI units, action timing, motor-driver modes, duty slew, battery voltage, RK4
stage torque, wrap crossings, capture dwell,
cost decomposition, invalid inputs, and deterministic tie-breaking. Do not tune or
correct physics merely to simplify an accelerated backend; report suspected
reference defects for a coordinated decision.

## Objective, inputs, and ownership

Inputs are `docs/contracts/ROLLOUT_BACKEND_CONTRACT.md`, simulator and motor code
under `python/pidpendulum/`, and configurations referenced by the fixture generator.
This workstream owns `tools/generate_rollout_reference.py`,
`tests/fixtures/rollout/`, `tests/rollout/test_reference_fixtures.py`,
`tests/rollout/test_reference_mutations.py`, and proposed revisions to the rollout
contract specifying shapes and tolerances. It does not own backend code, physical
model fitting, or maintained controller profiles.

## Deliverables and constraints

- Explicit input/output tensor and metadata definitions
- Binary64 vectors spanning positive, negative, boundary, and invalid cases
- Per-output/horizon tolerances and critical identical-decision requirements
- Deterministic regeneration command and fixture provenance
- Tests detecting sign, order, timing, term-omission, and classification changes

The complete fixture set must be no larger than 5 MiB unless a sprint amendment
records why a larger set is required. Generated values derive from named
code/configuration revisions and are never hand-edited as independent truth.

## Acceptance, review, and handoff

Two consecutive regenerations from the same revision and configuration must produce
identical file hashes. Mutation tests must independently change state ordering,
action sign, one-step timing, one cost term, and one terminal classification; every
mutation must make its corresponding test fail.

Run from the repository root:

```sh
pixi run python -m pytest -q tests/rollout/test_reference_fixtures.py tests/rollout/test_reference_mutations.py
pixi run check
```

Contract freeze requires independent review before WS03–WS05 claim conformance.
Handoff includes the frozen contract,
fixtures, tolerances, commands, suspected model issues, and nonclaims.

Nonclaim: matching these vectors proves implementation parity, not physical truth.
