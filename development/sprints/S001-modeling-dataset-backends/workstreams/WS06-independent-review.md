# S001.WS06 — Independent final integration review and disposition

Status: `InProgress`

## Agent prompt

Independently review the exact integrated S001 candidate without repairs. The
reviewer must not have authored WS01–WS05. Confirm WS04 freeze identity was preserved,
replay clean-clone smoke execution, verify output validation and claims, and return
`Pass`, `CorrectionRequired`, or `Reject` using the review template.

## Inputs and ownership

Depends on WS05. Own only `docs/reviews/S001-final-review.md` and disposable evidence.
Review exact commit/diff and artifact hashes. Review authority grants no installation,
network/archive mutation, hardware, commit, push, or publication.

## Required adverse review

Replay every S001 command and add at least one test for:

- frozen contract/fixture substitution after WS04;
- output validation omitted before success;
- reference mismatch hidden by changed tolerance;
- ignored `results/`, DVC cache, or personal configuration required by smoke; and
- observational fields incorrectly compared as deterministic, or vice versa.

## Acceptance and handoff

The review record identifies exact boundary, independence, commands, adverse tests,
findings, decision, corrections, physical-input disposition, frozen artifacts, and
nonclaims. A changed candidate after blocking correction requires successor review.

Run at minimum:

```sh
pixi run check
```

Handoff states whether S001 may complete, whether S002 has reproducible physical
inputs, and what remains blocked. Review does not authorize S002 or promote an
artifact.
