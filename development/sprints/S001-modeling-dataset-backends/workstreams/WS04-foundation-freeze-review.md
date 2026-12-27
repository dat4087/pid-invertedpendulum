# S001.WS04 — Independent contract and custody freeze review

Status: `Completed`

## Agent prompt

Independently review the exact WS01–WS03 candidate before integration begins. The
reviewer must not have authored those workstreams. Verify the complete/retained
inventory boundaries, retrieval claims, custody, schemas, scalar semantics,
tolerance derivation, fixture provenance, mutation coverage, and claims. Do not
implement repairs. Return `Pass`, `CorrectionRequired`, or `Reject`.

## Inputs and ownership

Depends on WS01–WS03. Own only
`docs/reviews/S001-foundation-freeze-review.md` and disposable reviewer evidence.
Review exact diff/artifact hashes. Review authority grants no installation,
network/archive mutation, hardware, commit, push, or publication.

## Required adverse tests

Replay all WS01–WS03 commands and add at least one test for:

- a file omitted from the complete `results/` enumeration;
- a non-hardware JSONL incorrectly retained as physical evidence;
- local-only or unverified archive data claimed reproducible;
- inspected/related data labeled untouched holdout;
- wrong state order, sign, timing, or terminal decision accepted; and
- a tolerance or expected output edited without fixture regeneration.

## Acceptance and handoff

The review record identifies candidate boundary, reviewer independence, commands,
adverse tests, blocking/advisory findings, exact frozen hashes, physical-input
disposition, decision, and nonclaims. Blocking correction requires a successor
review. A `Pass` freezes WS01–WS03 artifacts for WS05; it does not complete S001 or
authorize later sprints.
