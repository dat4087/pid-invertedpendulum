# S006.WS02 — Independent foundation-freeze review

Status: `Completed`

## Agent prompt

Independently review the exact WS01 candidate without repairs. Confirm it preserves
the S002 identities, thresholds, group roles, measured/derived distinctions,
calibration semantics, and custody rules and is sufficient for A00/A10 execution.
Replay tests and add disposable adverse cases for identity substitution, missing
provenance/uncertainty, assumed voltage labeled measured, group-role leakage, raw
mutation, outcome-dependent randomization, fitting-protocol drift, fit/development
leakage, and candidate-threshold substitution. Return `Pass`,
`CorrectionRequired`, or `Reject`.

## Objective

Prevent implementation and physical collection against ambiguous or incomplete
contracts.

## Prerequisites and authoritative inputs

- Depends on WS01 at an exact committed candidate.
- Inputs: WS01 diff/artifacts plus the frozen S002 plan, protocol, policies, and
  final review.

## Ownership

- May modify only `docs/reviews/S006-foundation-freeze-review.md`.
- May use disposable temporary evidence; may not repair candidate files.

## Deliverables

A review recording candidate identity, independence, commands, adverse tests,
findings, disposition, frozen interfaces, and blocked scope.

## Implementation constraints

No hardware, installation, archive/DVC mutation, result collection, commit, push,
training, fitting, or promotion. A correction requires a successor review of the
corrected exact candidate.

## Required tests and verification

```sh
pixi run python -m pytest -q config/tests tests/data
pixi run check-docs
```

## Acceptance criteria

- `Pass` only if every downstream-required field, exact path, runnable command,
  group/reset boundary, fitting choice, and consequential decision rule is
  mechanical enough for independent implementations to agree on scientific
  meaning and custody.
- At least the six named adverse classes are exercised and rejected.
- Review also attacks scheduler priority, voltage stratum, counterbalancing,
  batch/group identity, phase transition, maximum duration, and no-input abort.
- Review explicitly states that `Pass` freezes contracts but authorizes no hardware.
- Golden fixtures must represent each consequential algorithm class (A00 ordering,
  normal scheduling, a hysteresis boundary, retry ordering, and manifest chaining).
  Exhaustive duplication of every unit-test boundary, abort path, phase permutation,
  or scheduler record is not required when the maintained validator and focused
  tests already enforce the frozen rule.
- A correction review may not introduce a new blocking requirement unless it
  identifies a concrete ambiguity, custody failure, safety failure, or divergent
  scientific result permitted by the candidate. Additional desirable coverage is
  recorded as later implementation work rather than extending the freeze loop.

## Non-goals and nonclaims

No assessment of physical performance or parameter accuracy.

## Review requirement

Independent reviewer who did not author WS01.

## Handoff

`Pass` unblocks WS03/WS04 implementation; other dispositions name exact corrections
and leave them blocked.
