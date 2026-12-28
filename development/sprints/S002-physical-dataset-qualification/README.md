# S002 — Physical dataset qualification

Status: `Completed`

Specification maturity: `Executable`

Owner: Project owner

Integration owner: `S002.WS05`

Program roadmap: [Physics-plus-residual modeling roadmap](../PHYSICS_PLUS_RESIDUAL_ROADMAP.md)

Applicable policies: all policies under [`docs/development/`](../../../docs/development/)

Required independent reviews: protocol freeze through `S002.WS02`; final evidence,
qualification, and experiment plan through `S002.WS06`

## Authorization status

Planning, implementation, repository writes, and read-only analysis within S002 are
authorized. Hardware operation, destructive action, dependency installation,
external archive mutation, commit, push, and publication remain separately
authorized. This plan does not grant those authorities.

## Objective and user value

Determine exactly which parts of the reproducible physical dataset can support a
physics-plus-learned-residual model that predicts arm and pendulum angle and angular
rate over one 5 ms control interval and over 20 intervals (100 ms). Issue a binary
qualification for motor/arm characterization, swing-up, capture, and upright
balance. For every failed or restricted qualification, produce a ranked physical
experiment plan and a future untouched-holdout allocation.

S002 evaluates evidence and defines the future learning boundary. It does not train
a neural model, change the Furuta equations, collect new hardware data, optimize a
capture trajectory, or deploy to the BeagleBone Blue.

## S001 evidence incorporated

- S001 completed with `ReproduciblePhysicalInputs`.
- The exact inventory contains 1,250 enumerated files, 401 retained physical
  telemetry sources, and 23 related acquisition groups.
- Every retained source is archived, previously inspected, and `unassigned`.
- No source has a recorded calibration identity; absence is evidence, not permission
  to infer one.
- No existing source can become an untouched physical holdout.
- Dataset/run schemas, scalar state order, action meaning, timing, reference fixture,
  and numeric tolerances passed independent review.

## Terminology

| Term | Meaning in S002 | Not to be confused with |
| --- | --- | --- |
| Related acquisition group | Sources produced by one correlated physical acquisition identity; the indivisible unit for split and coverage counts. | Individual files or adjacent windows. |
| Usable interval | Contiguous records satisfying frozen signal, timing, validity, and provenance rules. | A repaired or interpolated raw interval. |
| Window | A deterministic 5 ms or 100 ms input/target example wholly inside one usable interval. | An independent physical run. |
| Regime | One declared operating region: motor/arm characterization, swing-up, capture, or balance. | A dataset split. |
| Signal provenance | Whether a value was measured, commanded, applied, estimated, derived, assumed, or unavailable. | Signal quality. |
| Full qualification | The regime meets every frozen threshold for both declared prediction horizons and required causal inputs. | Proof a learned model will improve prediction. |
| Reduced qualification | A named subset of regimes, horizons, voltage conditions, directions, or outputs meets every applicable threshold. | Permission to generalize beyond that subset. |
| Untouched holdout | Newly acquired related groups whose outcomes influence no model or threshold decisions. | Existing inspected validation evidence. |

## Scope and non-goals

### In scope

- freeze a machine-readable suitability protocol before aggregate outcomes;
- verify source hashes and read only the S001-retained 401-source boundary;
- audit fields, units, calibration, clocks, provenance, gaps, and validity;
- deterministically annotate regimes and derive traceable 5 ms/100 ms windows;
- assign existing related groups only to fit, development, validation, or excluded;
- measure coverage and quality by related group, not sample count alone;
- issue exact regime/output/horizon qualifications; and
- specify ranked new experiments and future holdout custody.

### Non-goals

- neural training, architecture search, normalization fitting, or feature selection;
- claiming existing inspected data are an untouched holdout;
- changing raw bytes, silently interpolating gaps, or inventing calibration;
- collecting data or energizing hardware;
- changing the physics model, controller, estimator, or runtime; and
- PyTorch, MPS, Mojo/MAX, benchmarking, or Blue deployment.

## Prerequisites and authoritative inputs

- [`config/datasets/source_inventory.yaml`](../../../config/datasets/source_inventory.yaml),
  retained-list SHA-256
  `ef01398b78bf77b4438ee19c378bbecc7ba5fbbba68084aef841da4b681edee0`
- [`config/datasets/source_archive.yaml`](../../../config/datasets/source_archive.yaml),
  DVC directory object `76dc556ff2a7117e0e07d8287fc98fd2.dir`
- [`config/datasets/existing_results.yaml`](../../../config/datasets/existing_results.yaml)
- [`config/schemas/dataset_manifest.schema.json`](../../../config/schemas/dataset_manifest.schema.json)
- [`config/schemas/experiment_run.schema.json`](../../../config/schemas/experiment_run.schema.json)
- [`docs/contracts/ROLLOUT_BACKEND_CONTRACT.md`](../../../docs/contracts/ROLLOUT_BACKEND_CONTRACT.md)
- S001 foundation and final reviews under [`docs/reviews/`](../../../docs/reviews/)
- S001 reviewed implementation commit
  `b63415f5a56e0a3c99ac4a875564c6b96a8fd949`
- DVC 3.x and the locked Pixi environment; no new dependency is planned

WS01 records the exact SHA-256 of every consumed input. A mismatch blocks S002; it
cannot be treated as a harmless regeneration.

## Shared interfaces and invariants

- State order is `[arm_position_rad, pendulum_position_rad,
  arm_velocity_rad_s, pendulum_velocity_rad_s]` in SI units.
- A causal example contains only information available at its initial boundary:
  current/bounded-history state and validity, requested/applied motor action, bridge
  mode, battery-voltage provenance, and declared physical parameters.
- Prediction targets are state changes at exactly 5 ms and 100 ms. Missing 100 ms
  coverage may permit an explicitly one-step-only reduced qualification.
- Raw physical bytes and S001 source identities never change.
- Related acquisition groups are indivisible across fit/development/validation.
- Existing groups remain `inspected`; none may receive split role `holdout`.
- Measured, applied, commanded, estimated, derived, and assumed values remain
  distinct. Assumed battery voltage cannot satisfy measured-voltage coverage.
- Sensor/estimator invalidity is labeled, not silently removed. Windows crossing
  excluded gaps remain traceable exclusions.
- WS01's protocol is frozen by WS02 before WS03 reads aggregate outcomes. A later
  threshold change requires amendment, re-review, and complete replay.

## Required protocol decisions before outcomes

WS01 encodes these categories and thresholds in
`config/datasets/s002_qualification_protocol.yaml` and its schema:

1. Required signal/provenance matrix for each regime and output.
2. Exact regime boundaries, upright convention, and inclusive edges.
3. Window construction at 5 ms and 100 ms; no window crosses a source, related
   group, reset, invalid interval, or gap longer than one nominal period.
4. Maximum missing required samples of 1% per group and maximum absolute sample-time
   error of 0.5 ms at the 99th percentile for a 200 Hz claim.
5. At least five independent groups and 100 nonoverlapping valid windows per claimed
   regime/horizon; at least two groups in each required direction.
6. Action coverage in zero plus absolute-duty bins `[0, 0.15)`, `[0.15, 0.35)`,
   `[0.35, 0.60)`, and `[0.60, 1.00]`. Full swing-up or capture qualification
   requires both signs in at least three nonzero bins and at least 25 windows per
   occupied sign/bin combination.
7. Measured battery voltage in at least 90% of qualified windows and at least three
   0.5 V-wide occupied bins. Otherwise scope is `fixed-or-assumed-voltage` and
   cannot support variable-voltage claims.
8. Every claimed physical coordinate names a calibration record or the result is
   `uncalibrated/raw-coordinate-only`.
9. Group-level split assignment is deterministic from a frozen seed and retains at
   least one validation group when six or more groups qualify. With fewer groups,
   the regime cannot claim independent validation.
10. Borderline cases resolve mechanically. Manual adjudication is an exclusion or
    protocol amendment, never an undocumented pass.

WS02 may correct these proposed numbers before freezing them, but without aggregate
regime outcomes. Later workstreams cannot weaken the reviewed thresholds.

## Workstreams and dependency graph

| ID | Specification | Depends on | Owned paths | Status |
| --- | --- | --- | --- | --- |
| `S002.WS01` | [`workstreams/WS01-qualification-protocol.md`](workstreams/WS01-qualification-protocol.md) | S001 | protocol/schema/tests | Completed |
| `S002.WS02` | [`workstreams/WS02-protocol-freeze-review.md`](workstreams/WS02-protocol-freeze-review.md) | WS01 | protocol review | Completed |
| `S002.WS03` | [`workstreams/WS03-signal-annotation.md`](workstreams/WS03-signal-annotation.md) | WS02 | audit/annotation/derived manifest | Completed |
| `S002.WS04` | [`workstreams/WS04-coverage-qualification.md`](workstreams/WS04-coverage-qualification.md) | WS03 | qualification analysis/report | Completed |
| `S002.WS05` | [`workstreams/WS05-experiment-holdout-plan.md`](workstreams/WS05-experiment-holdout-plan.md) | WS04 | experiment plan/integration | Completed |
| `S002.WS06` | [`workstreams/WS06-independent-review.md`](workstreams/WS06-independent-review.md) | WS05 | final review | Completed |

The order is serial at decision boundaries. No workstream may inspect a later gate's
outcomes before its prerequisite is frozen.

## Integration plan

WS05 owns shared sprint status, Pixi integration, the final summary, and consistency
across protocol, derived manifest, reports, and experiment plan. WS03 never edits raw
inputs. WS04 consumes only WS03 artifacts. WS05 cannot reclassify failed WS04
evidence; it translates failures into experiments. WS06 reviews an exact committed
candidate and performs no repairs.

## Sprint deliverables

- frozen qualification protocol and schema;
- source-field/provenance/calibration audit for all 401 sources;
- annotation vocabulary and deterministic window derivation;
- `PhysicalDerived` manifest with source hashes and record/time lineage;
- qualification by regime, output, horizon, direction, action, and voltage;
- coverage and limitation report;
- deterministic fit/development/validation assignments or exclusions;
- ranked experiment matrix and future untouched-holdout plan; and
- independent protocol-freeze and final review records.

## Final acceptance gates

| Gate | Evidence | Pass condition |
| --- | --- | --- |
| Input identity | Frozen input manifest | Every hash equals S001; exactly 401 sources/23 groups or S002 blocks |
| Protocol freeze | WS02 review | Independent reviewer returns `Pass` before aggregate analysis |
| Source audit | Audit and tests | All sources have field, provenance, clock, calibration, gap, and reader disposition |
| Derivation | Derived manifest/replay | Every window maps to source hash and record/time bounds; byte-identical regeneration |
| Leakage | Group/split validator | No group spans roles; no existing group is holdout |
| Qualification | Machine summary | Every regime/output/horizon is `qualified`, `reduced`, or `failed` with threshold evidence |
| Gap plan | Experiment matrix | Every failed gate maps to a ranked acquisition and stopping rule |
| Holdout | Custody plan | Future groups, allocation time, forbidden access, and release decision are explicit |
| Repository | Commands | Focused tests and `pixi run check` pass |
| Final review | WS06 record | Independent reviewer returns `Pass`; corrections require successor review |

## Allowed sprint dispositions

| Disposition | Exact meaning | Downstream consequence |
| --- | --- | --- |
| `DatasetQualified` | All four regimes meet both horizons, required outputs, measured-voltage, calibration, grouping, and validation gates. | S003 may retain full scope. |
| `QualifiedForReducedRegimes` | At least one exact regime/output/horizon/voltage subset passes every applicable gate; restrictions are machine-readable. | S003 uses only that subset or awaits data. |
| `DataInsufficient` | No subset meets minimum group/window, causal-input, lineage, or validation gates. | S003 pauses; the acquisition plan becomes next work. |

## Risks, nonclaims, and separately authorized actions

- File/window counts do not establish independent excitation or identifiability.
- Threshold passage does not prove neural residual improvement.
- Calibration absence may restrict scope to raw-coordinate or relative transitions.
- Existing validation evidence is inspected and is not a final physical holdout.
- S002 does not authorize DVC retrieval, analysis, derived-data writes, hardware,
  installation, commit, push, or publication.

## Scope amendments

None. Append date, evidence, affected contracts, and replay obligations.

## Completion summary

Final disposition: `DataInsufficient`. WS06 independently reviewed the exact
committed candidate and returned `Pass`; see
[`docs/reviews/S002-final-review.md`](../../../docs/reviews/S002-final-review.md).
No regime/output/horizon tuple passed every frozen gate. The integrated successor
plan binds calibration and physical parameters, adds independent motor and attached
dynamic groups, and preallocates 20 future groups with four untouched holdouts.
S003 physical residual-model claims remain blocked; software-only synthetic pipeline
work and explicitly exploratory analysis may continue.
