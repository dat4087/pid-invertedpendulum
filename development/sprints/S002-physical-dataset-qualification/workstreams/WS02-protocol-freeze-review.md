# S002.WS02 — Independent protocol-freeze review

Status: `Completed`

## Agent prompt

Independently review WS01 before aggregate source/regime outcomes are inspected.
Verify every threshold and decision is complete, causal, measurable, internally
consistent, bound to S001, and incapable of relabeling inspected data as holdout.
Do not repair files. Return `Pass`, `CorrectionRequired`, or `Reject`.

## Ownership and authority

- Depends on WS01 and may modify only
  `docs/reviews/S002-protocol-freeze-review.md`.
- Reviewer must not have authored WS01.
- Review authority grants no physical analysis, DVC mutation, hardware,
  installation, repair, commit, push, or publication.

## Required adverse tests

Attempt a missing causal input; overlapping regime/bin edges; a 100 ms window
crossing a gap/reset/group; assumed voltage satisfying measured coverage; an
inspected group labeled holdout; related-group split leakage; a threshold edited
without identity change; and reduced qualification that silently broadens scope.

## Acceptance and handoff

Record exact hashes, independence, commands, adverse tests, findings, and decision.
`Pass` freezes the protocol for WS03–WS05. Corrections require successor review.
This review does not qualify data or authorize analysis.

