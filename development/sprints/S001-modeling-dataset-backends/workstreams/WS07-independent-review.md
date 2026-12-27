# S001.WS07 — Independent review and disposition

Status: `Planned`

## Agent prompt

Independently review the exact S001 candidate without implementing repairs. Verify
sprint/workstream consistency, dataset custody, reference freeze, backend
conformance, benchmark fairness, reproduction, failed or contradictory evidence,
claims, and promotion records. Replay all commands named in WS01–WS06 and add at
least one test for each of these four failure modes: related records assigned to
different data splits, backend substitution, omitted output validation, and timing
that excludes a required component without saying so. Return
`Pass`, `CorrectionRequired`, or `Reject` using the independent-review template.

## Inputs, ownership, and constraints

Depends on WS06. The reviewer must not have authored WS01–WS06 candidate content.
It owns only the review record and reviewer-created disposable evidence unless a
correction workstream is separately authorized. Review authority does not grant
dependency installation, hardware, commit, push, or publication.

Review the exact commit/diff and artifact hashes. Confirm known physical runs are
not presented as untouched holdouts, only conforming backends are benchmarked,
timings include declared components, and recommendations match evidence. A finding
is blocking if it demonstrates a false claim, policy violation, unreproducible
required result, failed frozen contract, or unmet acceptance gate. Other suggested
improvements are advisory and do not change the decision.

## Acceptance and handoff

The review record identifies exact boundary, independence, commands, adverse tests,
findings, decision, required corrections, and nonclaims. A changed candidate after
blocking correction requires a successor review. In addition to the commands
replayed from WS01–WS06,
run from the repository root:

```sh
pixi run check
```

Handoff states whether S001 may complete, which backend candidates may advance to a
separate promotion decision, and what remains
blocked or rejected.

Nonclaim: review completion does not authorize implementation, physical tests,
promotion, commit, or synchronization.
