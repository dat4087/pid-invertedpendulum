# S001.WS09 — Physics-plus-learned-residual contract

Status: `Planned`

## Agent prompt

Define how a learned model corrects short-horizon errors from the maintained physics
model without replacing its known structure. Specify inputs, targets, state update,
training examples, losses, physical constraints, uncertainty, failure behavior, and
evaluation. The contract must cover swing-up, capture, and balance and must prevent
future backends from silently learning different problems.

## Objective, inputs, and ownership

Depends on WS02 and WS08. Inputs are the rollout contract, frozen reference
fixtures, dataset-suitability report, canonical state and action definitions, and
maintained plant configuration. This workstream owns
`docs/contracts/LEARNED_RESIDUAL_MODEL_CONTRACT.md`,
`config/schemas/learned_residual_model.schema.json`, contract tests under
`tests/learning/`, and proposed revisions to shared rollout metadata. It does not
own fitted weights, plant parameter fitting, backend implementations, or Blue
deployment.

## Required contract content

- Define the physics prediction, residual target, corrected prediction, state order,
  units, angle wrapping, action/voltage history, control interval, and reset rules.
- Define one-control-step and approximately 100 ms targets. If 100 ms is not an
  integer number of samples for a record, reject that example or apply one explicitly
  specified alignment method.
- Define causally available features; future measurements may not enter an input.
- Define losses for arm/pendulum angle and rate, multi-step drift, and any physical
  regularization. Name normalization statistics and the data split from which they
  may be computed.
- Define uncertainty/confidence output or state explicitly that the baseline has
  none. Define rejection behavior for invalid, missing, or out-of-distribution input.
- Define evaluation separately for swing-up, capture, and balance, including
  capture-state and controller-decision agreement where those labels are observable.
- Define the export boundary required for a future bounded C++/Blue implementation:
  input/output contract, maximum model artifact size, execution-time measurement,
  and parity tests. S001 does not select the limits or authorize deployment.

## Acceptance, review, and handoff

Contract examples must demonstrate physics-only prediction, residual correction,
zero-residual equivalence, wrapped-angle behavior, invalid input, and a 100 ms
multi-step prediction. Schema and tests must reject wrong state order, units,
horizon, model revision, and normalization provenance.

Run from the repository root:

```sh
pixi run python -m pytest -q tests/learning/test_learned_residual_contract.py
pixi run check
```

Independent review is required because this freezes the learning problem consumed
by WS10 and the backend comparison. Handoff includes the contract, schema, examples,
tests, unresolved decisions, and nonclaims.

Nonclaim: a well-formed residual contract does not prove that available data can
identify a useful correction.
