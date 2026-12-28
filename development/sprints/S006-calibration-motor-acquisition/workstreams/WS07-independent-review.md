# S006.WS07 — Independent final review

Status: `Planned`

## Agent prompt

Independently review the exact integrated S006 candidate without repairs. Verify
contract freeze, authorization records, raw immutability, group independence and
roles, measured-versus-derived provenance, timing/missingness/action/voltage
arithmetic, fit/development separation, parameter identifiability, failed evidence,
and claim boundaries. Replay all commands and attack consequential controls. Return
`Pass`, `CorrectionRequired`, or `Reject`.

## Objective

Decide whether the S006 evidence and its successor recommendation are trustworthy,
not whether the reviewer prefers a different model.

## Prerequisites and authoritative inputs

- Depends on WS06 at an exact committed candidate.
- Inputs include all S006 tracked artifacts plus hash-identified raw/derived bundles
  retrievable under existing local DVC/storage authority.

## Ownership

- May modify only `docs/reviews/S006-final-review.md`.
- May use disposable temporary copies/evidence; may not repair the candidate.

## Deliverables

A review recording independence, candidate/data/profile identities, commands,
adverse tests, findings, disposition, supported claims, blocked scope, and next gate.

## Implementation constraints

Test at least: profile/hash substitution; raw-byte mutation; omitted/duplicated
record; assumed voltage labeled measured; group split/relabel; fit use of development
data; failed gate hidden by aggregation; threshold/recipe drift; lineage break;
unidentifiable parameter presented as measured; and widened S003/A11 claims. No
hardware, installation, archive mutation, commit, push, training, or promotion.

Also attack falling/noisy/out-of-range voltage scheduling, altered random priority,
phase-order counterbalancing, skipped reset, automatic transition after a fault,
batch timeout, Mac/SSH loss, local-orchestrator/lease loss, and any claim that two
batches constitute six independent environmental sessions.
Test process/log/manifest/lease/state leakage between phases, voltage boundary
hysteresis and no-eligible behavior, discharge-only waiting, and deterministic
retry membership/order without trajectory inspection.

## Required tests and verification

```sh
pixi run s006-qualification
pixi run check
```

## Acceptance criteria

- Exact candidate and all evidence identities are recorded.
- Required adverse cases are rejected or produce the declared safe failure.
- Review arithmetic independently supports the recorded sprint disposition.
- `Pass` explicitly states the narrow successor scope and that it authorizes no
  hardware, holdout access, S003 training, or promotion.

## Non-goals and nonclaims

No candidate repair or subjective model redesign.

## Review requirement

Independent reviewer who did not author WS01, WS03, WS04, WS05, or WS06.

## Handoff

`Pass` completes S006. Corrections require implementation outside the review and a
successor independent review of the corrected exact candidate.
