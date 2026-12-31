# S006 — Calibration and motor/arm dataset foundation

Status: `InProgress`

Specification maturity: `Executable`

Owner: Project owner

Integration owner: `S006.WS06`

Program roadmap: [Physics-plus-residual modeling roadmap](../PHYSICS_PLUS_RESIDUAL_ROADMAP.md)

Applicable policies: all policies under [`docs/development/`](../../../docs/development/)

Required independent reviews: foundation freeze through `S006.WS02`; final evidence
and successor recommendation through `S006.WS07`

## Authorization status

Planning and repository documentation for S006 are authorized. Implementation,
local non-hardware tests, and read-only inspection require the normal task
authorization. A named unpowered/manual A00 session or each powered A00/A10 batch
requires explicit authorization at execution time. An authorized powered batch may
run without operator interaction between phases, but the operator remains present
and able to use the cutoff because no independent motor-power watchdog is installed.
This sprint does not authorize physically unattended hardware, installation,
archive/DVC mutation, destructive action, commit, push, publication, model training,
controller promotion, or holdout inspection.

## Objective and user value

Close the first two dependencies exposed by S002's `DataInsufficient` result:

1. create immutable, complete calibration and physical-parameter profiles from the
   `S002-A00` procedure; and
2. acquire six independently initialized, measured-voltage motor/arm groups using
   the `S002-A10` procedure, then fit and freeze a version-2 physical profile.

The result is a trustworthy motor/arm foundation for later validation and attached
pendulum acquisition. S006 does not train the learned residual or claim that the
complete swing-up, capture, and balance dataset is qualified.

## Terminology

| Term | Meaning in S006 | Not to be confused with |
| --- | --- | --- |
| Procedure | A predeclared sequence of measurements or powered actions. | Permission to execute it. |
| Group | One independently initialized complete acquisition bundle and the indivisible split unit. | A file, pulse, or analysis window. |
| Profile v1 | Directly measured calibration and physical quantities frozen after A00. | Parameters inferred from A10 trajectories. |
| Profile v2 | Motor/arm parameters fitted only from the five A10 fit groups and frozen after development review. | A promoted full-pendulum model. |
| Development group | The sixth A10 group, usable for method and threshold decisions. | Independent validation or untouched holdout. |
| Dry run | Recipe generation, validation, and runtime exercise with motor output disabled. | A powered characterization run. |
| Automated batch | One predeclared mechanical configuration executing six logical-group phases without prompts or manual actions between them. | One acquisition group or permission for physical absence. |
| Interaction-free | The batch needs no operator response after its final start confirmation and stops itself. | Physically unattended operation. |

## Scope and non-goals

### In scope

- translate S002-A00/A10 into versioned schemas, specifications, profiles, manifests,
  recipes, preflight checks, and deterministic analysis;
- verify 200 Hz logging of raw sensors, measured battery voltage, requested/applied
  action, bridge state, clocks, validity, faults, and anonymous identities;
- execute A00 after separate authorization and freeze profile-v1 hashes;
- dry-run and then execute two separately authorized, interaction-free A10 batches:
  six detached phases followed, after manual attachment and recalibration, by six
  restrained phases;
- preserve raw bytes, assign groups before outcome inspection, create derived
  evidence with lineage, fit profile v2, and determine the next acquisition gate.

### Non-goals

- S002-A11 validation/holdout or S002-A20/A21 attached-dynamics acquisition;
- PyTorch training, neural architecture selection, S003 scientific evaluation,
  Mojo/MAX benchmarking, trajectory optimization, or controller tuning;
- reading future holdout outcomes, qualifying capture/balance behavior, or promoting
  a model/controller to the Blue.

## Prerequisites and authoritative inputs

- S002 disposition and review: [`S002 README`](../S002-physical-dataset-qualification/README.md)
  and [`final review`](../../../docs/reviews/S002-final-review.md).
- Reviewed acquisition-design input: [`s002_data_gap_matrix.yaml`](../../../config/experiments/s002_data_gap_matrix.yaml),
  plan ID `s002-data-gap-and-holdout-v1`.
- Frozen qualification protocol:
  [`s002_qualification_protocol.yaml`](../../../config/datasets/s002_qualification_protocol.yaml),
  canonical SHA-256 `cd50f54f1b7d907e66ccf333783039a735f355771d7db6a62333c0067d057986`.
- Existing schemas and runtime interfaces under `config/schemas/`,
  `python/pidpendulum/`, and `hardware/beaglebone_blue/runtime/` are inputs until
  WS01 identifies exact changes.
- Build/test entry point: the repository's locked Pixi environment.

The S002 matrix remains planning-only and grants no execution authority. WS01 and
WS02 produce/freeze the S006 execution contract; the user separately authorizes
each named manual session or powered batch. Any mismatch in the bound S002
identities blocks implementation until reviewed; an agent may not silently
regenerate the plan against different evidence.

## Shared interfaces and invariants

- Sampling is 200 Hz (`0.005 s`) with monotonic release and sample clocks.
- Raw records are immutable. Corrections, calibration, unwrap, exclusion, and
  windows are versioned derived data with source-record lineage.
- Required signals and identities are exactly those in the S002 gap matrix.
- State order remains arm angle, pendulum angle, arm rate, pendulum rate, in radians
  and radians/second; raw counts are retained alongside derived state.
- Motor polarity, encoder scale/direction, ADC mapping/dead zone, voltage units,
  bridge semantics, and angle conventions must be explicit profile fields.
- Removing and reinstalling the pendulum can change its shaft-to-ADC angular offset.
  Every detach/reattach event is therefore a recorded configuration change, not
  ordinary run-to-run variation. The pendulum reference count must be checked before
  and after the change; every reattachment creates a new calibration-instance
  identity even when the observed reference is unchanged, and derived data must use
  the instance active during acquisition.
- The six logical A10 groups each contain one detached and one restrained phase.
  Mechanical work is blocked: acquire detached phases 01–06, attach the pendulum
  once, establish a new calibration instance, then acquire restrained phases 01–06.
  A logical group becomes complete only when its matching phases both pass custody
  checks. Before each phase, command zero output for at least 10 seconds, require
  absolute arm rate below `0.05 rad/s` throughout the final 2 seconds, reset the
  estimator/runtime state, and bind the predeclared group seed.
- The detached phases form one automated batch and the restrained phases form a
  second. The batches use frozen counterbalanced permutations so a group early in
  one configuration is late in the other. Within phases, a balanced randomized
  design prevents direction, duty, and bridge mode from having a fixed relationship
  to elapsed time or battery discharge.
- Before execution, every action block receives a seed-derived priority within its
  voltage stratum. At each block boundary, the Blue-local scheduler reads battery
  voltage, selects an eligible block in that stratum while minimizing the frozen
  group/direction/duty imbalance score, and records the voltage, eligible set,
  scores, priorities, selection, and reason. It never changes block contents or
  acceptance rules. Voltage outside `7.0–8.49 V`, a required fault, failed settling,
  logging failure, transition timeout, or lease loss aborts the batch to safe output.
  No batch may exceed 45 minutes.
- Every sample carries a batch ID as well as group, phase, calibration-instance, and
  block IDs. The batch is only an orchestration envelope: after every phase, the
  runner finalizes and hashes its log, revokes the lease, verifies safe disarmed
  output, exits the native process, then starts a fresh process, lease generation,
  estimator/controller state, manifest, and log. No telemetry or runtime state
  continues across phases. Failure of any separation check blocks the next phase.
  These boundaries preserve six independently initialized acquisition groups, while
  analysis must not represent two shared physical batches as six independent
  environmental sessions.
- Five groups are assigned `fit`; one is assigned `development` before performance
  outcomes are examined. None may be called validation or holdout.
- No interpolation repairs physical evidence. A failed group remains evidence and
  is replaced only by a new, independently identified group.
- Tracked artifacts contain no credentials, usernames, personal paths, or other PII.

## Workstreams and dependency graph

| ID | Specification | Depends on | Parallel with | Owned paths | Status |
| --- | --- | --- | --- | --- | --- |
| `S006.WS01` | [`workstreams/WS01-foundation-contracts.md`](workstreams/WS01-foundation-contracts.md) | S002 | None | profile/acquisition schemas, candidate specs, contract tests | Completed |
| `S006.WS02` | [`workstreams/WS02-foundation-freeze-review.md`](workstreams/WS02-foundation-freeze-review.md) | WS01 | None | foundation review only | Completed |
| `S006.WS03` | [`workstreams/WS03-a00-calibration.md`](workstreams/WS03-a00-calibration.md) | WS02 | None | A00 tooling, profiles, A00 bundle/report | Blocked — tooling complete; physical A00 authorization/evidence required |
| `S006.WS04` | [`workstreams/WS04-a10-tooling-dry-run.md`](workstreams/WS04-a10-tooling-dry-run.md) | WS02 | WS03 implementation only | A10 recipes/tooling/tests | Completed |
| `S006.WS05` | [`workstreams/WS05-a10-acquisition.md`](workstreams/WS05-a10-acquisition.md) | WS03, WS04 | None | six raw group bundles and execution ledger | Planned |
| `S006.WS06` | [`workstreams/WS06-analysis-integration.md`](workstreams/WS06-analysis-integration.md) | WS05 | None | derived dataset, v2 profile, report, sprint integration | Planned |
| `S006.WS07` | [`workstreams/WS07-independent-review.md`](workstreams/WS07-independent-review.md) | WS06 | None | final review only | Planned |

WS03 and WS04 may implement in parallel only after WS02 freezes shared contracts.
WS04 cannot execute hardware; WS05 cannot begin until both predecessors complete.

## Integration plan

WS01 freezes schemas and exact paths before dependent implementation. WS03 owns A00
and WS04 owns A10 implementation in disjoint paths. WS05 writes only new immutable
raw bundles and the execution ledger. WS06 is the sole owner of shared status,
Pixi integration, derived manifests, the fitted v2 profile, and the final report.
WS07 reviews an exact committed candidate and performs no repairs.

## Sprint deliverables

- reviewed calibration, physical-profile, acquisition-manifest, and recipe contracts;
- hashed calibration profile v1 and physical-parameter profile v1;
- validated output-disabled A10 dry run and preflight;
- five fit and one development raw groups, or an explicit incomplete-acquisition
  disposition retaining every attempt;
- deterministic derived evidence, coverage/quality results, and fitted physical
  profile v2 when its gates pass;
- a reviewed decision to proceed to A11, repeat a named A00/A10 deficiency, revise
  instrumentation, or stop.

## Final acceptance gates

| Gate | Evidence | Pass condition |
| --- | --- | --- |
| Foundation freeze | WS02 review | Independent disposition is `Pass` before A00/A10 implementation is accepted |
| A00 schema validity | Profile validation | Every field has value or explicit unavailable status plus unit, method, provenance, uncertainty, and anonymous hardware identity |
| A00 gate completeness | Profile validation | Every protocol-required calibration and physical-parameter field has a measured or derived value; any unavailable required value returns `FoundationBlocked` |
| Calibration repetition | A00 report | Three repetitions in each required direction/order are retained; residuals and dead-zone exclusions are reported without interpolation |
| Dry run | WS04 tests/log | Output remains disabled; both complete six-phase batches, recipes, manifests, clocks, aborts, hashes, and all required fields validate |
| Batch automation | WS04 fault-injection tests | After one start, transitions require no operator input; every phase gets a distinct finalized log, manifest, process, lease generation, and reset state; every injected fault, timeout, invalid voltage, separation failure, or lease loss blocks later phases and commands safe output; each batch duration is <=45 minutes |
| Group custody | Allocation and manifests | Exactly five planned fit IDs and one planned development ID are assigned before outcome inspection; no group spans roles |
| A10 usable groups | Qualification report | At least five fit plus one development group pass identity/hash, timing, and missingness gates |
| Timing/missingness | Per-group report | Missing required slots <=1%; nearest-rank p99 absolute timing error <=0.5 ms |
| Action coverage | Coverage report | Both signs occupy at least three nonzero duty bins with >=25 usable windows per sign/bin at both horizons; each plant scope has >=100 windows per horizon |
| Voltage coverage | Campaign coverage report | Across the six groups, >=90% of otherwise usable windows have complete measured-voltage sequences and at least three 0.5 V bins are occupied; every group still records measured voltage for every raw sample or an explicit invalid/missing value |
| Candidate adequacy | Frozen WS01 fitting protocol and WS06 report | The predeclared development metrics and numeric decision rule pass; failure retains profile-v2 as rejected evidence and cannot produce a readiness disposition |
| Repository | Commands recorded by WS06 | Focused S006 tests and `pixi run check` pass |
| Final review | WS07 record | Independent disposition is `Pass`, including custody and adverse checks |

Failure of a scientific/acquisition gate does not pressure an agent to alter a
threshold. It produces a named replacement/revision recommendation and may complete
the sprint with `AcquisitionIncomplete`.

## Allowed sprint dispositions

| Disposition | Meaning | Consequence |
| --- | --- | --- |
| `MotorFoundationCandidateReady` | A00 and all A10 data-quality, coverage, identifiability, and predeclared development-adequacy gates pass; profile v2 is frozen as an A11 candidate, not validated. | A successor may plan A11 and attached acquisition; S003 remains blocked pending the rest of the qualified physical dataset. |
| `CalibrationReadyAcquisitionIncomplete` | A00 passes, but one or more A10 gates do not. | Acquire only named replacement/coverage groups under a successor or amendment. |
| `FoundationBlocked` | Calibration, instrumentation, safety preflight, or required identity cannot pass. | Powered acquisition stops; resolve the named blocker before retry. |
| `AcquisitionAborted` | Owner stops hardware work or safety/runtime behavior requires termination. | Preserve attempts and issue no readiness claim. |

## Risks, nonclaims, and separately authorized actions

- A charged battery may not naturally cover three voltage strata; voltage-stratum
  handling must be predeclared without falsifying measured voltage.
- Reattaching the pendulum at exactly the previous sensor count is difficult and can
  confound repeatability. WS01 must freeze a campaign order that minimizes
  detach/reattach events while preserving group identities, records every event,
  and prevents post-outcome reordering. Mechanical configuration may be blocked;
  direction, duty, and bridge order remain randomized within each block.
- Battery decline can confound time, group, direction, and duty. Counterbalanced
  phase/action ordering and the measured-voltage-stratified scheduler reduce
  deterministic alignment and confounding; they retain voltage as a causal input
  but do not eliminate batch/time correlation or manufacture voltage coverage. If
  three bins are not observed, the gate fails and only a separately
  planned supplemental batch may close it.
- Motor current is not a required signal because the present hardware does not
  provide a qualified current measurement. No current-dependent claim follows.
- Without motor current, profile v2 cannot separately identify winding-current,
  torque-constant, bridge-loss, and mechanical-load effects unless the frozen
  identifiability analysis proves otherwise; unresolved effects remain explicit
  lumped parameters.
- Profile v2 may lump unidentifiable motor, arm, friction, and drive effects; its
  identifiable parameterization must be frozen before fitting.
- Passing S006 does not qualify pendulum dynamics, swing-up, capture, balance, a
  learned residual, or a deployable controller.
- Hardware actions, DVC/archive writes, installs, commit, push, and publication each
  require separate authorization.
- Physically unattended powered execution remains prohibited until an independently
  tested external circuit can remove motor power or force TB6612 standby after loss
  of its bounded heartbeat. The AM335x watchdog and software lease do not satisfy
  that requirement.

## Scope amendments

### Pendulum reattachment calibration control

Before implementation, the project owner reported that pendulum removal and
reattachment cannot reliably reproduce the same angle-sensor count. S006 therefore
treats each reattachment as a calibration-instance boundary, requires reference
checks around it, and requires WS01 to minimize configuration changes using a
predeclared blocked order. This clarification affects WS01, WS03, WS04, and WS05;
it changes neither S002 qualification thresholds nor split roles.

### Automated compound batches and battery counterbalancing

The project owner requested practical automated batches rather than repeated manual
start confirmations. S006 now combines six detached phases into one batch and six
restrained phases into a second, with automatic settling, resets, logging, phase
isolation, and abort. Seeded counterbalanced phase/action ordering and an auditable
voltage-stratum scheduler prevent deterministic alignment with battery discharge.
Authorization moves from each phase to each batch. Because the current hardware has
no independent motor-power watchdog, batches are interaction-free but remain
operator-monitored; physical absence is outside S006 authority.

## Completion summary

Not started.
