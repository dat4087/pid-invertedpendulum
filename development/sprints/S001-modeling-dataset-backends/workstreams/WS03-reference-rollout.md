# S001.WS03 — Scalar rollout contract and deterministic fixtures

Status: `Completed`

## Agent prompt

Freeze the maintained non-batched Python simulator into small reviewable input and
expected-output fixtures. Specify shapes, state order, units, action timing, voltage,
motor-driver modes, duty slew, RK4 evaluation, wrapping, capture dwell, cost terms,
invalid input behavior, and deterministic tie handling. Report suspected physics
defects; do not alter physics to simplify future accelerated implementations.

## Inputs and ownership

Inputs are `docs/contracts/ROLLOUT_BACKEND_CONTRACT.md`, simulator/motor code under
`python/pidpendulum/`, and named committed configuration. Own
`python/pidpendulum/rollout/reference.py`,
`tools/generate_rollout_reference.py`, `tests/fixtures/rollout/`,
`tests/rollout/test_reference_fixtures.py`,
`tests/rollout/test_reference_mutations.py`, and proposed contract revisions. Do not
own accelerated backend code, physical fitting, or controller profiles.

## Required fixture coverage

Cover downward/upright rest; positive/negative drive; brake/coast; slew; voltage and
parameter variation; both motion directions and angle crossings; equality
boundaries; dwell/reset; invalid shape/timing/parameter/NaN/infinity; scalar/batch
shape expectations; and accumulating drift. The complete fixture set must not exceed
5 MiB without a recorded sprint amendment.

Numerical tolerances must be named per output and horizon with a documented
derivation. Critical classification and candidate-order decisions require exact
agreement. Tolerances cannot be loosened after a future backend result is observed.

## Verification and acceptance

Two consecutive generations from the same revision/configuration must produce
identical file hashes. Mutation tests independently alter state order, action sign,
one-step timing, one cost term, and one terminal classification; each mutation must
fail its corresponding test.

Run from the repository root:

```sh
pixi run python -m pytest -q tests/rollout/test_reference_fixtures.py tests/rollout/test_reference_mutations.py
pixi run check
```

Acceptance is binary when every required category has a named fixture, regeneration
is byte-identical, mutation tests fail as intended, and suspected reference defects
are either resolved centrally or recorded as blockers.

## Handoff and nonclaims

Handoff includes contract revision, fixtures, generator, tolerance derivation,
commands, and limitations. Matching fixtures proves implementation parity, not
physical truth.
