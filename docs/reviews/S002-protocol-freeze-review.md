# S002.WS02 — Qualification protocol freeze review

Decision: `CorrectionRequired`

## Reviewer independence and authority

- Reviewer: independent agent assigned to `S002.WS02`
- Relationship to implementer: did not author `S002.WS01`
- Review-only authority: inspect the exact metadata-only dirty-tree candidate,
  replay validation, create in-memory synthetic mutations, and write this record
- Actions not authorized: implementation repair, raw physical telemetry access,
  aggregate outcome analysis, DVC or external mutation, hardware, dependency
  installation, commit, push, publication, or promotion

No raw physical record was opened, retrieved, summarized, or analyzed during this
review.

## Exact candidate boundary

- Base commit: `033702160d5306697523022e9698362733ccbaa7`
- Tracked binary-diff SHA-256, excluding this review file:
  `c0eb4fb50161710b9777e35f0fed13087f70cf54263043d986cc6757db2d1a01`
- Canonical untracked manifest: six lexically ordered entries formatted as content
  SHA-256, two spaces, repository-relative path, and newline; manifest SHA-256:
  `7cd6c43fbd28193756702abee63877d98933ebacb397462d8659f81e26104f99`
- Candidate artifacts:
  - protocol YAML:
    `217cc91394af33d510acd6c942f30d450c4ff30f9b7e484117d8def9dd6f4da0`
  - protocol schema:
    `8c3fc8364c6503955b4d9b702d964cb173dd941d4a3a1ab7bb2a05d77758ce2f`
  - protocol implementation:
    `faee1a1373474375f8d7d3b35e28d3e4e7af62afee2da457d93156e2b482a33c`
  - protocol tests:
    `99d6b20da96dbdb1ea62e2a294e06c945e30eae4ffe40971ea98bd812d5e8194`
  - protocol documentation:
    `4902fa1f65d48a01e8ac50976197bea7c068f455569ccf3eb3851b35512d55bd`
  - package initializer:
    `2774ca5ce5243af1694cafa1e182dc0c7c5614dbb026c837c992071b639e1205`
- Parsed candidate protocol canonical SHA-256:
  `57e1b62d77c5d752587092550d4c5314e3f52a91e135b16b3acd05d10e5d1f4f`
- S001 boundary claimed by the candidate: reviewed commit
  `b63415f5a56e0a3c99ac4a875564c6b96a8fd949`, 401 sources, 23 related
  groups, retained-list SHA-256
  `ef01398b78bf77b4438ee19c378bbecc7ba5fbbba68084aef841da4b681edee0`

The validator independently matched all six named S001 metadata hashes. Existing
sources remain declared `inspected` and may be fit, development, validation, or
excluded, never holdout.

## Claims and gates reviewed

- Exact S001 metadata identity without reading physical payloads
- Causal inputs and target/provenance vocabulary
- Regime and absolute-duty edge ownership
- 5 ms and 100 ms horizons, timing, gaps, resets, and lineage boundaries
- Group, window, direction, action, voltage, calibration, and validation thresholds
- Existing-data custody and group-level split isolation
- Full, reduced, and failed decision semantics and downstream scope restriction
- Whether WS03–WS05 can implement the protocol without inventing missing rules

## Checks replayed

| Check | Result |
| --- | --- |
| `PYTHONPATH=python pixi run python -m pidpendulum.dataset_qualification.protocol` | Pass; emitted the canonical identity above |
| `pixi run python -m pytest -q tests/data/test_qualification_protocol.py` | Pass: 11 |
| `pixi run check` | Pass: 347 Python, 17 native, and 50 runtime-integration tests; 7 skipped |
| `git diff --check` before this review | Pass |

Passing maintained tests establishes that the implemented subset is internally
consistent. It does not satisfy the WS01 acceptance statement that valid synthetic
full/reduced/failed decisions pass and every required mutation fails, because no
qualification-decision or derived-window object is implemented.

## Required adverse testing

All mutations used parsed synthetic metadata only.

| Required attack | Result |
| --- | --- |
| Missing causal input | Rejected when `battery_voltage` was removed. |
| Overlapping regime/action edges | Rejected for shared inclusive capture/balance edge and shared excluded duty edge. |
| 100 ms window crossing a gap/reset/group | Removing `reset` from the protocol boundary set is rejected, but no window schema/validator exists with which to present a crossing 100 ms window, gap endpoints, reset, or group transition. Required adverse behavior is unimplemented. |
| Assumed voltage satisfying measured coverage | Changing full-claim input provenance to `assumed` is rejected, but no decision/coverage validator exists to reject a synthetic result that counts assumed windows toward the 90% measured threshold. Required outcome behavior is unimplemented. |
| Inspected data labeled holdout | Adding holdout to permitted existing roles is rejected. |
| Related-group split leakage | The protocol names the group as indivisible, but no assignment schema/validator exists to present one group in two roles. Required adverse behavior is unimplemented. |
| Threshold edited without identity change | Changing minimum windows per required sign/bin from 25 to 1, maximum gap periods from 1 to 99, assignment seed from 2002 to 7, or calibration-required from true to false was accepted under the same fixed protocol ID. Failed. |
| Reduced scope silently broadened | Changing `fixed-or-assumed-voltage` to `all-voltage-generalization`, or deleting `calibration_scope` from reduced dimensions, was accepted. No reduced-decision tuple validator exists. Failed. |

## Findings

| Severity | Finding and evidence | Required correction |
| --- | --- | --- |
| Blocking | The schema and validator do not freeze all declared thresholds or reduced-scope rules. Multiple consequential edits listed above validate under `s002-physical-dataset-qualification-v1`. Several nested schema objects also allow unspecified fields and values. | Enumerate and enforce every numeric threshold, boolean, vocabulary, scope string, required regime/sign list, reduced dimension, failure code, seed, and validation threshold. Add a maintained mutation test for each frozen decision. A threshold change must produce a new reviewed protocol identity/revision rather than retain the same authority. |
| Blocking | No schema or validator represents a derived window, coverage evidence, group assignment, or full/reduced/failed decision. Therefore crossing gaps/resets/groups, assumed-as-measured voltage, group split leakage, and widened reduced tuples cannot be submitted to the executable contract. This directly misses WS01 acceptance and leaves WS03–WS05 to invent decision logic after outcomes are visible. | Add compact synthetic contract types and pure validators for window eligibility/lineage, coverage evidence, group-role assignment, and exact decision tuples. Implement all eight WS02 adverse cases without reading physical outcomes. Freeze these interfaces before WS03. |
| Blocking | Prediction target semantics are ambiguous. The sprint says targets are state changes at 5 ms/100 ms, while the protocol lists state field names without declaring future absolute state versus delta from the initial state. The allowed causal state history is likewise described only as `initial_state`, despite the sprint allowing current/bounded-history state. | Declare exact target equations, units, endpoint convention, and whether each output is absolute future state or delta. Declare the causal history fields, length, sampling, padding/reset behavior, and provenance, or explicitly forbid history in S002. |
| Major | Regime/window annotation is not operationally complete. The protocol gives upright-error edges and precedence but not whether a window's regime is determined at its initial sample, required at every sample, or split/excluded when it crosses a regime edge. `detached-or-restrained` also combines physically distinct motor/arm topologies without a required scope label. | Define sample-to-window regime assignment, edge-crossing behavior, invalidity precedence across the full horizon, and separate or explicitly scope detached versus restrained plant configurations. |
| Major | Several measurable quantities lack a calculation rule: direction meaning; missing-fraction numerator/denominator; timing-error reference clock and percentile method; voltage-bin origin and edge ownership; nonoverlapping-window selection order; and deterministic group assignment algorithm/role counts. A seed alone does not define a split. | Add formulas, edge ownership, stable ordering/tie rules, and the exact seeded assignment algorithm with minimum role counts. Provide small synthetic examples for downstream implementers. |
| Major | The protocol requires `physical_parameters` and calibrated physical coordinates but does not enumerate the parameter vector, per-output calibration identities, or which reduced raw/relative outputs remain valid when calibration is absent. This is not sufficient to define inputs for the intended physics-plus-residual predictor. | Enumerate each causal physical parameter and provenance, calibration binding per state coordinate, and the exact output/claim restrictions for uncalibrated data. |

## Coherence and downstream usability

The high-level direction is coherent with a physics-plus-residual predictor: it
separates regimes, freezes two control-relevant horizons, requires causal action and
voltage, preserves provenance, counts independent groups, and prevents existing
inspected evidence from becoming holdout. The proposed numerical gates are explicit
enough to review as policy choices.

They are not yet a complete executable handoff. WS03 cannot deterministically build
100 ms examples without target, history, timing, regime-crossing, and gap rules.
WS04 cannot calculate full/reduced decisions without coverage and decision schemas,
direction/bin definitions, and exact restriction logic. WS05 cannot prove that a
reduced scope was preserved because the restriction tuple is neither constrained
nor validated. Those omissions create precisely the post-outcome discretion this
freeze is intended to remove.

## Evidence and claim audit

- Supporting evidence: exact input binding, maintained focused/full test results,
  enforced basic causality, edge ownership, measured-voltage declaration, and
  inspected-data holdout prohibition
- Contradicting evidence: six accepted consequential protocol mutations and four
  required adverse cases without representable executable inputs
- Holdout custody valid: at the declarative protocol level, yes; no physical outcome
  or holdout was inspected
- Limitations/nonclaims visible: dataset qualification, residual improvement,
  calibration validity, and hardware authorization remain unclaimed
- Promotion distinct from work state: yes; no dataset, model, backend, or controller
  is promoted

## Decision

`CorrectionRequired`. The protocol is a useful declarative draft, but it is not
complete, mechanically frozen, or unambiguous enough to govern WS03–WS05. WS03 must
not inspect aggregate physical outcomes until a corrected complete protocol and its
synthetic decision/window validators receive a successor WS02 `Pass`.

This decision authorizes no repair, raw-data access, outcome analysis, DVC or
external mutation, hardware, later workstream, commit, push, publication, or
promotion.

---

# Protocol amendment review — calibrated and raw window targets

Amendment decision: `Pass`

This review covers the pre-WS03 amendment prompted by format-only probing. The
previous `Pass` and all earlier correction history remain intact. The reviewer made
no repair and changed only this record. The reviewer did not open raw telemetry or
analyze aggregate outcomes; the candidate records that only representative format
records were viewed before this amendment, and no WS03 aggregate artifact is
present in the reviewed diff.

## Exact amendment boundary

- Base commit: `99c09030865a060d4bfb01a4c0306e487681fadf`
- Tracked binary-diff SHA-256, excluding this review:
  `87401fb73c558bc77a3b58428f42731ddae3456f1d0d7cb9b2e290fdb5506eeb`
- The candidate changes exactly four protocol-owned files:
  - protocol YAML:
    `3649e4bbf74aaef6cd1f0254c7cc05911ff8e03391fd57d6dc744d221f7323a3`
  - protocol implementation:
    `17df15ae7e68c3fd3c7ce8421dcf940a4eaad2f2b166a7c079e36108ad4980f3`
  - focused tests:
    `5dcd88fc0b4720262e2e884889e69ad4b92cac050ac31c57da153c37b7651521`
  - protocol documentation:
    `1f02305842671570b153929aceb54dac1d3a9a6d477beb0132937c5dc71c942d`
- The unchanged qualification schema SHA-256 is
  `a68903f88ab9e155debbe0f34f673b932d326ccdfb4402f2df94a9403c9cf19b`.
- Amended parsed canonical protocol SHA-256:
  `cd50f54f1b7d907e66ccf333783039a735f355771d7db6a62333c0067d057986`.

## Amendment verification

The protocol now contains two explicit and mutually exclusive target contracts:

- `calibrated-si`: `absolute-future-state`, endpoint included, continuous/unwrapped
  angles, and only the four SI state targets; and
- `uncalibrated-raw-coordinate-only`: `raw-coordinate-delta`, endpoint raw value
  minus initial-boundary raw value, and only `arm_count_delta` and
  `pendulum_adc_delta` in counts.

The same calibration-scope relationship is enforced by both the window validator
and qualification-decision validator. Independent constructed metadata established:

| Combination | Window | Decision |
| --- | --- | --- |
| Calibrated scope + absolute future SI targets | Accept | Accept |
| Uncalibrated scope + raw coordinate deltas | Accept | Accept |
| Calibrated scope + raw coordinate deltas | Reject | Reject |
| Uncalibrated scope + absolute future SI targets | Reject | Reject |

Empty or mixed target sets cannot bypass the required subset and representation
checks. The existing five-sample causal history, endpoint, horizon, lineage,
topology, provenance, split, and qualification-scope contracts are unchanged.

## Checks

| Check | Result |
| --- | --- |
| Protocol command | Pass; emitted canonical SHA-256 `cd50f54f...d057986` |
| Focused protocol tests | Pass: 23 |
| Independent four-way window/decision target matrix | Pass |
| Documentation coverage | Pass |
| `git diff --check` | Pass |

No new blocking, major, or advisory finding was identified within the amendment.

## Replay obligations and decision

`Pass`. The amended protocol supersedes the previously frozen canonical hash for
all S002 work after this point. WS03–WS05 must bind
`cd50f54f1b7d907e66ccf333783039a735f355771d7db6a62333c0067d057986`
and the artifact hashes above.

Any window, audit, coverage, split, qualification, or experiment-plan artifact
created using the prior protocol hash is invalidated and must be regenerated and
revalidated from its authoritative inputs. Format-only observations may guide the
reader mapping but are not qualification evidence; their source groups remain
`inspected` and cannot become holdout. Because no aggregate outcome was analyzed
and no downstream derived artifact exists in this candidate, no outcome threshold
or qualification decision requires withdrawal.

This amendment pass permits WS03 to begin only under its existing authorization and
the amended identity. It does not itself authorize DVC retrieval, raw-data analysis,
hardware, external mutation, a qualification claim, promotion, commit, push, or
publication.

---

# Third successor review — calibration/output cross-product

Third-successor decision: `Pass`

This minimal mandatory review addresses only the last blocker identified above.
All earlier review history remains intact. The reviewer performed no repair and
edited only this record. No raw physical telemetry, DVC payload, or aggregate
physical outcome was accessed.

## Exact corrected boundary

- Base commit: `033702160d5306697523022e9698362733ccbaa7`
- Tracked binary-diff SHA-256, excluding this review:
  `c0eb4fb50161710b9777e35f0fed13087f70cf54263043d986cc6757db2d1a01`
- Canonical six-entry untracked manifest SHA-256, excluding this review:
  `336d1b5243f4d5d3deb9b92bb9fc3f08d1c7deea125c79b86cbb4d31ab1c4357`
- Artifact hashes:
  - protocol YAML:
    `6e3250e77988d418283bbf78111e2b88b58ec69fce618339f5a0a5097961e5be`
  - schema:
    `a68903f88ab9e155debbe0f34f673b932d326ccdfb4402f2df94a9403c9cf19b`
  - implementation:
    `c46e8c857ccb1121ca8694dca126821e2c32eac7080e2393ca2b3c2ed5149753`
  - tests:
    `b1258ada39de1450aa4a6a1d6e471d707e16f79914611070aba9a5d53b9584cb`
  - documentation:
    `1c9c61b323e811bd3492c63b27acf10f893f90d0c1cca2dc6f3a79c65a34984c`
  - package initializer:
    `2774ca5ce5243af1694cafa1e182dc0c7c5614dbb026c837c992071b639e1205`
- Parsed canonical protocol SHA-256 remains exactly
  `1b1196291d44912caa2a577f60623d3814e9c278da74f4f6963374ad69047a1f`.

## Verification

The decision validator now enforces the calibration/output relationship in both
directions:

- `uncalibrated-raw-coordinate-only` accepts a nonempty subset only of
  `arm_count_delta` and `pendulum_adc_delta`;
- `calibrated-si` accepts a nonempty subset only of `arm_position_rad`,
  `pendulum_position_rad`, `arm_velocity_rad_s`, and
  `pendulum_velocity_rad_s`;
- `arm_count_delta` under `calibrated-si` is rejected; and
- calibrated SI state targets under `uncalibrated-raw-coordinate-only` are rejected.

Both valid combinations passed independent constructed-metadata checks. Both
crossed combinations failed with the named qualification error.

| Check | Result |
| --- | --- |
| Protocol command and canonical identity | Pass; exact required hash emitted |
| Focused protocol tests | Pass: 23 |
| Independent two-way calibration/output adverse matrix | Pass |
| Documentation coverage | Pass |
| `git diff --check` | Pass |

The full repository gate passed in the immediately preceding review at 359 Python,
17 native, and 50 runtime-integration tests with 7 skipped. This correction changes
only the decision cross-field guard and its focused maintained test; the focused
suite and proportionate hygiene were therefore replayed here.

## Decision

`Pass`. The exact protocol, validators, rules, and hashes recorded by this third
successor review are frozen for S002.WS03–WS05. The original blockers and every
required adverse case now have a maintained, executable disposition, including the
two-way calibration/output constraint.

This pass authorizes no raw-data retrieval or analysis by itself, hardware, DVC or
external mutation, model or dataset promotion, commit, push, or publication. It
does not qualify any physical evidence; all 401 existing sources remain inspected
and no untouched holdout is claimed.

---

# Second successor review — constrained decision and split contracts

Second-successor decision: `CorrectionRequired`

This section reviews the next corrected dirty-tree candidate. Both preceding
`CorrectionRequired` decisions remain review history. The reviewer performed no
repair and edited only this record. No raw physical telemetry, DVC payload, or
aggregate physical outcome was opened or analyzed.

## Exact boundary

- Base commit: `033702160d5306697523022e9698362733ccbaa7`
- Tracked binary-diff SHA-256, excluding this review:
  `c0eb4fb50161710b9777e35f0fed13087f70cf54263043d986cc6757db2d1a01`
- Canonical six-entry untracked manifest SHA-256, excluding this review:
  `a544809c446d60a8d2b9dce5bc2f926d91f0a13b7460cc89dfd3a2243279028f`
- Artifact hashes:
  - protocol YAML:
    `6e3250e77988d418283bbf78111e2b88b58ec69fce618339f5a0a5097961e5be`
  - schema:
    `a68903f88ab9e155debbe0f34f673b932d326ccdfb4402f2df94a9403c9cf19b`
  - implementation:
    `9ace37fbfc10890e869350c0f73a95cd02224e4e17dc0be760eb0408e573e545`
  - tests:
    `8d43a47de05ce45e571007d88aafc58208639162935d9aae1fc52ac38d8a154a`
  - documentation:
    `1c9c61b323e811bd3492c63b27acf10f893f90d0c1cca2dc6f3a79c65a34984c`
  - package initializer:
    `2774ca5ce5243af1694cafa1e182dc0c7c5614dbb026c837c992071b639e1205`
- Parsed canonical protocol SHA-256:
  `1b1196291d44912caa2a577f60623d3814e9c278da74f4f6963374ad69047a1f`
- S001 remains bound to 401 sources, 23 related groups, and retained-list SHA-256
  `ef01398b78bf77b4438ee19c378bbecc7ba5fbbba68084aef841da4b681edee0`.

## Verification and prior-finding disposition

| Check | Result |
| --- | --- |
| Protocol command and exact metadata binding | Pass; emitted the required canonical hash |
| Focused protocol tests | Pass: 23 |
| `pixi run check` | Pass: 359 Python, 17 native, and 50 runtime-integration tests; 7 skipped |
| Documentation and diff hygiene | Pass |

All earlier named attacks now pass review:

- every tested consequential protocol edit is rejected under revision 1 by the
  canonical identity;
- attached, detached, and restrained plant scopes are explicit and constrained by
  regime in both windows and decisions;
- arbitrary action scope, direction scope, and failure codes are rejected;
- an uncalibrated reduced decision accepts the two declared raw-delta targets and
  rejects calibrated SI targets;
- window regime is enumerated, crossing is Boolean, motor-arm topology is checked,
  and each causal input has a constrained provenance vocabulary;
- history/horizon forbidden crossings, assumed-as-measured voltage, group leakage,
  holdout assignment, missing dimensions, and voltage broadening remain rejected;
- the split preimage is UTF-8 decimal seed, colon, and group ID; SHA-256 is converted
  to unsigned big-endian order with group ID as tie break; allocation is exact for
  counts below and at/above six; and input reversal produces identical assignments.

For the independent eight-group vector, the stable order was `group-0`, `group-1`,
`group-2`, `group-7`, `group-4`, `group-5`, `group-6`, `group-3`; roles were one
validation, one development, then six fit. Target endpoint, five-sample history,
regime crossing/invalidity, direction, timing, binning, selection, calibration
bindings, physical-parameter vector, and plant-topology rules remain explicit and
content-frozen.

## New adverse finding

| Severity | Finding and evidence | Required correction |
| --- | --- | --- |
| Blocking | The output/calibration relation is enforced only from uncalibrated scope to raw targets. A reduced decision with `calibration_scope: calibrated-si` and `outputs: [arm_count_delta]` validates. This is internally contradictory: raw count/ADC deltas are not calibrated SI outputs, and the tuple can misstate the evidence scope passed to WS03–WS05. | Enforce the converse: `calibrated-si` permits only the four SI state outputs, while `uncalibrated-raw-coordinate-only` permits only the two raw-delta outputs. Add maintained positive and negative cross-product tests for both calibration scopes. |

The named request that uncalibrated decisions accept only the two raw-delta targets
is satisfied. The remaining failure is the inverse case required for the same scope
dimension to be coherent and incapable of mislabeling raw evidence as calibrated.

## Decision

`CorrectionRequired`. The candidate resolves all preceding findings except this
single cross-field decision inconsistency. Because calibration scope is an explicit
qualification dimension and existing inputs have no calibration identity, it must
be corrected before the protocol is frozen or aggregate outcomes are inspected.

Existing evidence remains inspected/unassigned and no holdout, qualification,
suitability, model, or promotion claim is created. This decision authorizes no
repair, raw-data access, aggregate analysis, DVC mutation, hardware, later
workstream, commit, push, publication, or promotion.

---

# Successor review — corrected qualification protocol

Successor decision: `CorrectionRequired`

This section is the mandatory successor review of the corrected WS01 candidate.
The original `CorrectionRequired` review above is preserved as history. The
reviewer did not author or repair WS01 and modified only this review record. No raw
physical telemetry or aggregate physical outcome was opened, retrieved, or
analyzed.

## Successor candidate boundary

- Base commit: `033702160d5306697523022e9698362733ccbaa7`
- Tracked binary-diff SHA-256, excluding this review file:
  `c0eb4fb50161710b9777e35f0fed13087f70cf54263043d986cc6757db2d1a01`
- Canonical six-entry untracked manifest SHA-256, excluding this review and using
  the format defined above:
  `e4fdc6d1a405d5eefd62ae5cff0760c473fce4ee96414d9d5ffdf86bfbb080c3`
- Corrected artifacts:
  - protocol YAML:
    `4cdef24283c3956b74eba9a3a20e544ddf8ac14661d0a4ecab54a059ce562ba7`
  - protocol schema:
    `a68903f88ab9e155debbe0f34f673b932d326ccdfb4402f2df94a9403c9cf19b`
  - protocol implementation:
    `bc08c673fff9c44fe475de2df3bd129c11d85c34462527633c1cc90576623b53`
  - protocol tests:
    `4823eee5493f02873d946ac9f9067afb8361f54f599cf0cea58ac1b287943f53`
  - protocol documentation:
    `7f4ab65616df84b19a3c1b93725e3db36d036dec8af13bf5e68514ee478cf62f`
  - package initializer:
    `2774ca5ce5243af1694cafa1e182dc0c7c5614dbb026c837c992071b639e1205`
- Frozen parsed-protocol canonical SHA-256:
  `22d485d4a8d755d9ee9632caa21b941aa6ed55975d7ca15877686de85135a89f`
- S001 identity remains commit
  `b63415f5a56e0a3c99ac4a875564c6b96a8fd949`, 401 sources, 23 groups,
  and retained-list SHA-256
  `ef01398b78bf77b4438ee19c378bbecc7ba5fbbba68084aef841da4b681edee0`.

## Checks and correction disposition

| Check | Result |
| --- | --- |
| Protocol command and exact S001 metadata hashes | Pass; emitted the frozen canonical identity above |
| Maintained WS01 tests | Pass: 21 |
| `pixi run check` | Pass: 357 Python, 17 native, and 50 runtime-integration tests; 7 skipped |
| Documentation coverage and diff hygiene | Pass |

Disposition of the original findings:

- Consequential protocol edits are now rejected by explicit rules and the frozen
  canonical identity. The six prior accepted mutations all fail.
- Pure validators now represent windows, group assignments, voltage/group coverage,
  and qualification tuples. They reject the originally required forbidden
  crossings, assumed-voltage shortfall, group leakage, inspected holdout, missing
  reduced dimensions, and invalid voltage broadening.
- Targets are explicitly absolute continuous/unwrapped endpoint states. Causal
  history is exactly five 5 ms samples, oldest to newest, including the initial
  boundary, without padding or forbidden-boundary crossing.
- Initial-boundary regime assignment, crossing labels, full-history/full-horizon
  invalidity, applied-duty direction, timing reference/error, nearest-rank
  percentile, voltage-bin formula, stable greedy window selection, parameter vector,
  coordinate calibration bindings, and separate detached/restrained window scopes
  are recorded and content-frozen.

## Replayed and additional adverse tests

All attacks used only constructed metadata.

| Attack | Result |
| --- | --- |
| Missing causal voltage sequence | Rejected. |
| Overlapping regime and duty edges | Rejected. |
| History/horizon crossing source, gap, reset, related group, or invalid interval | Rejected by the window validator; incomplete/padded five-sample history is also rejected. |
| Assumed voltage counted toward measured coverage | Recalculated from per-window provenance; 80% measured is rejected against 90%, while exactly 90% passes. |
| Existing inspected group assigned holdout | Rejected. |
| One related group in multiple split roles | Rejected. |
| Prior threshold, gap, seed, calibration, voltage-scope, and dimension edits under revision 1 | Rejected. |
| Missing reduced dimension or `all-voltage-generalization` | Rejected. |
| Arbitrary reduced `action_scope` | **Accepted**. |
| Arbitrary reduced `direction_scope` | **Accepted**. |
| Arbitrary failure code | **Accepted**. |
| Uncalibrated decision naming the documented raw-coordinate targets | **Rejected**, because decision outputs permit only the four calibrated SI state names. |

## Successor findings

| Severity | Finding and evidence | Required correction |
| --- | --- | --- |
| Blocking | The reduced-decision validator checks that `action_scope` and `direction_scope` fields exist but accepts every value. It also accepts arbitrary failure-code strings. A tuple containing `action_scope: anything`, `direction_scope: anything`, and an invented failure code validates. This still permits the exact silent reduced-scope broadening WS02 must prevent. | Freeze allowed action and direction scope vocabularies or a structured subset schema, validate failure codes against the protocol vocabulary, and add adverse tests for broadening each dimension and inventing a failure code. |
| Blocking | Detached and restrained motor/arm evidence is separated at the window level but `plant_scope` is absent from the eight-dimensional qualification tuple. WS04 therefore cannot issue or preserve a qualification for one topology without either merging them or encoding scope in an unconstrained action string. | Add `plant_scope` as an exact decision dimension with attached/detached/restrained allowed values and full/reduced consistency rules. Test that detached evidence cannot yield a restrained or topology-unspecified claim. |
| Blocking | The protocol documents uncalibrated permitted targets as `arm_count_delta` and `pendulum_adc_delta`, but the decision validator rejects any output outside the four calibrated SI state names. Thus the declared `uncalibrated-raw-coordinate-only` reduced path cannot produce a valid tuple. | Define separate calibrated and raw-coordinate output vocabularies and enforce their relationship to `calibration_scope`, target representation, and units. Add positive and negative synthetic reduced decisions. |
| Major | The split rule string `sha256-seed-plus-group-id-ascending` does not specify byte encoding, delimiter/canonical serialization, digest-to-sort-key conversion, or allocation behavior below six groups. Different conforming implementations can produce different assignments despite the same seed. | Specify the exact hash preimage bytes and sort key, tie behavior, and role allocation for every qualifying group count; provide deterministic vectors. |
| Major | The window validator records only one `regime_crossing` flag and does not validate its type or consistency with crossing evidence. It also accepts arbitrary regime strings and arbitrary provenance values as long as provenance keys are present. | Constrain regime, crossing flag, each provenance value, identifiers/hashes, and their consistency in the pure validator or an equivalent schema before WS03 emits the artifact. |

## Decision and boundary

`CorrectionRequired`. The corrected candidate resolves the original protocol-content
freeze, causal-window, outcome-contract, and operational-definition gaps, but the
remaining tuple holes still allow scope broadening and make two documented reduced
paths non-representable. WS03 must not open aggregate outcomes until these contracts
receive a successor WS02 `Pass`.

The existing-data holdout boundary remains valid and no qualification, model,
dataset suitability, or promotion claim is made. This review authorizes no repair,
raw-data access, outcome analysis, DVC or external mutation, hardware, later
workstream, commit, push, publication, or promotion.
