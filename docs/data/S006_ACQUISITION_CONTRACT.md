# S006 calibration and motor/arm acquisition contract

Status: candidate contract for independent S006.WS02 freeze review.

## Purpose and authority

This document explains the machine-readable
[`s006-a00-a10-v1`](../../config/experiments/s006_a00_a10.yaml) contract. The YAML
and its four schemas are authoritative for fields and numeric rules; this document
explains intent, boundaries, failure behavior, and operator meaning.

[`s006_contracts.py`](../../python/pidpendulum/s006_contracts.py) is the mandatory
versioned semantic validator. Schemas reject malformed documents; the validator
rejects consequential cross-field or value substitutions and verifies bound input
hashes. Every later S006 producer and consumer must call it rather than implementing
an informal subset.

The contract is planning-only. It does not authorize calibration activity, motor
power, a compound batch, DVC/archive mutation, model promotion, or publication.
Each named unpowered session and each powered batch still needs explicit authority.

## Evidence identities and paths

The plan binds the reviewed S002 gap matrix, frozen qualification protocol, and
independent final review by SHA-256. A mismatch blocks execution rather than causing
automatic regeneration against different evidence.

| Artifact | Path |
| --- | --- |
| Candidate execution plan | `config/experiments/s006_a00_a10.yaml` |
| Calibration profile v1 | `config/calibration/s006_calibration_profile_v1.yaml` |
| Direct physical profile v1 | `config/physical_parameters/s006_physical_parameter_profile_v1.yaml` |
| Effective fitted profile v2 | `config/physical_parameters/s006_physical_parameter_profile_v2.yaml` |
| Raw acquisition root | `results/s002-acquisition/` |
| Append-only execution ledger | `results/s002-acquisition/s006-execution-ledger.jsonl` |
| Derived dataset manifest | `config/datasets/s006_motor_arm.yaml` |
| Compact result report | `docs/data/S006_MOTOR_ARM_REPORT.md` |

Raw records are immutable. Calibration changes, exclusions, unwrapping, state
estimation, fitting, and windows are derived revisions with source-record lineage.

## Profile field semantics

Every calibration or physical-parameter field records a status, value, units,
method, provenance, uncertainty, and anonymous hardware identity. `unavailable`,
`invalid`, and `excluded` preserve negative evidence but cannot satisfy the A00 gate
for a protocol-required field. A complete profile therefore differs from a merely
schema-valid incomplete profile.

The maintained validator also enforces the field dictionary, not merely presence.
Counts and references are numeric in `count`; scale factors use `count/revolution`
or `count/rad`; signs are exactly `-1` or `+1`; and dead zones are ordered pairs of
raw-count endpoints. Direct physical fields use their declared SI dimensions.
Effective gains use `rad/s2/(V*duty)`, decay terms use `1/s`, and Coulomb terms use
`rad/s2`. Each field has one exact versioned method identifier and status class:
calibration/direct fields use `s006-a00-<field>-v1`, gravity uses
`conventional-standard-gravity-CGPM-1901`, and effective fields use
`s006-a11-effective-fit-v1`. A00 provenance must be below the retained
`results/s002-acquisition/a00/` root, while effective-fit provenance must be below
`results/s002-acquisition/a11/`; gravity cites `CGPM-1901`. Every field hardware
identity must equal its profile's anonymous hardware identity. These rules reject
free text, prefixed but invented methods, unrelated evidence, dimension
substitutions, and cross-device assembly.

The `sha256` field is the SHA-256 of canonical UTF-8 JSON with mapping keys sorted,
compact separators, ASCII escaping, and the top-level `sha256` field omitted. It is
not a hash of a self-referential file. The maintained validator calculates and
checks this identity; any content mutation requires a new hash and profile revision.

The calibration profile records the arm encoder and pendulum ADC separately. A
pendulum reattachment always creates a new calibration-instance identity, even if
the hanging reference count happens to match. Samples use the instance active when
they were acquired; an offset is never silently transferred across reassembly.

The direct physical profile contains all fields in the frozen S002 physical
parameter contract. No motor-current measurement is required, but current-dependent
quantities must still have a defensible measured or derived value to pass A00. If
that cannot be established with recorded method and uncertainty, A00 returns
`FoundationBlocked` instead of inventing a value.

## A00 measurement procedures

A00 uses one enumerated unpowered/manual session where practical. It repeats arm
encoder ten-revolution traversals three times in each direction, pendulum reference
angle passes three times in each direction, geometry/mass readings at least three
times, and free decay three times from each of 10 and 20 degrees. Dead-zone samples
remain excluded and are never interpolated.

The direction and ADC reference-angle order is precommitted using seed `600001`.
Every trial identity contains the category factors and one-based repetition, so the
order includes all six encoder trials and all 24 ADC trials rather than merely the
unique factor levels. Each trial is canonical JSON, prefixed by seed and category,
hashed with SHA-256, and sorted by ascending digest. The calibration profile binds
the seed plus generated and completed orders. Outcomes cannot influence this order.

Any bounded powered motor-reference measurement is a separate authorization. The
profile stores the raw observations and method, not only the resulting constant.
Manual transcription uses independent double entry. Deterministically derived fields
must regenerate from the retained observations; original timestamps and manually
observed values remain immutable inputs rather than purported regenerated output.

Geometry uses three caliper readings from named pivot datums; mass uses three scale
readings after a recorded zero check; center of mass uses three balance-point
readings from the pivot datum. Link inertias use the declared rectangular-link model,
recorded compact point masses, and the parallel-axis theorem. Pendulum free-decay
envelope and period fit the gravity plus viscous and smoothed-Coulomb model at 10 and
20 degrees. An unpowered manual arm release provides the initial effective arm-drag
estimate.

Motor terminal resistance uses three lead-corrected readings at separated rotor
positions. Back-EMF uses the recorded voltage/speed reference with an explicit bound
on unmeasured current loss. The torque constant derives from the back-EMF constant
using SI permanent-magnet motor reciprocity; it is not independently measured.
Reduction ratio uses counted rotor/output revolutions or a hash-bound datasheet.
Driver and brake path resistance derive from temperature-bound driver on-resistance
and measured winding resistance. Every derivation records its equation and propagated
uncertainty. If these methods cannot support a required value, A00 blocks.

## Groups, batches, and custody

Five groups are permanently assigned `fit`; one is permanently assigned
`development`. Assignment precedes all S006 outcomes. No S006 group is validation or
holdout, and no file or window can move between group roles.

Each logical group contains a detached and a restrained phase. The automation
envelope uses two operator-monitored, interaction-free batches to avoid repeated
pendulum removal:

1. all six detached phases in the frozen seeded order;
2. one pendulum attachment and a new calibration instance; and
3. all six restrained phases in the counterbalanced frozen order.

The batch is not the scientific acquisition-group boundary. A phase ends by closing
and hashing its log and manifest, revoking its lease, verifying safe/disarmed output,
and exiting the native process. The next phase gets a new process instance, lease
generation, estimator/controller state, manifest, and log. Any state, process,
lease, manifest, or telemetry continuity blocks the next phase. These boundaries
provide independent initialization, while the final analysis still reports that the
six groups share two environmental batch sessions.

Every phase manifest records its zero-based position in the batch. A first phase
must have null predecessor identities. Every later complete phase must identify the
previous manifest, process, lease generation, and closed log, while using a distinct
process and lease. Exactly one raw-telemetry, scheduler-decision, and separation-
ledger file is required. The scheduler summary path/hash must equal its file entry,
and the manifest plan identity must equal the frozen semantic-plan hash.
The batch-chain validator additionally consumes the actual ordered manifests. It
requires consecutive indices and one batch/attempt identity, hashes the preceding
manifest, and matches its process, lease, and raw-log identities to the successor's
predecessor fields. The preceding termination must prove safe output, lease
revocation, and process exit. Non-null but invented predecessor strings therefore
cannot establish custody.

Before a phase starts, output remains zero for at least 10 seconds and absolute arm
rate must stay below `0.05 rad/s` for the final 2 seconds. The runner then resets all
dynamic state and binds the predeclared group seed. Failed settling ends the attempt.

## Action design

Seed ownership is singular. Batch seeds break ties between otherwise equally
balanced action blocks. Group seeds are not used for normal action scheduling; they
break retry-order ties only, by hashing the group seed, new attempt identity, and
group identity. Retry ordering first ranks `failed`, then `aborted`, then
`not-started`; completed phases are never eligible. Trajectory values are forbidden
inputs to the retry plan.

Each group/phase has three repetitions of every combination of:

- direction: negative or positive;
- absolute duty: 0.10, 0.25, 0.45, or 0.70; and
- terminal bridge: COAST or BRAKE.

Drive duration decreases with duty (1000, 500, 250, and 125 ms respectively) and is
followed by 1000 ms in the declared terminal mode and a 5-second zero-output pause.
Existing native supervisor limits remain authoritative and may abort a block earlier;
the runner never weakens them to complete coverage.

The plan hash-binds the runtime envelope, prior characterization envelope, and
native characterization runtime. It freezes STANDBY on fault, `70 rad/s` maximum arm
rate, `35 rad/s` maximum pendulum rate, 7.00–8.49 V battery range, 0.70 maximum duty,
a 500 ms lease renewed every 100 ms, 100 ms deadline tolerance, and 45-minute batch
deadline. A fault cannot restart automatically. The existing explicit acknowledgment
that no independent motor-power watchdog is installed remains mandatory.

Three repetitions produce 288 blocks per six-phase batch. Even the 125 ms
very-high-duty block supplies at least 36 campaign-wide nonoverlapping 100 ms
opportunities for each direction/duty cell after both terminal modes are counted.
The declared pauses, terminal intervals, drive intervals, and phase settling total
about 32 minutes nominally, leaving margin below the 45-minute hard deadline for
process transitions and ordinary settling variation.

The seeded balanced order reduces deterministic association between action and time.
It cannot eliminate environmental batch correlation, which remains a reported
limitation.

## Battery-voltage scheduler

The scheduler uses the median of the final 200 valid battery samples during settled
zero output, rounded to 0.01 V. Loaded voltage never selects the next block. Initial
strata are low 7.00–7.49 V, nominal 7.50–7.99 V, and high 8.00–8.49 V. After initial
classification, transitions require one-second medians at 7.55 V upward from low,
7.45 V downward from nominal, 8.05 V upward from nominal, or 7.95 V downward from
high. This 0.05 V hysteresis prevents boundary chatter.

The scheduler considers pending blocks in the current phase and labels the chosen
block with the current stratum. It minimizes
`1000000*direction_count + 1000*duty_count + bridge_count` using counts within that
stratum. The deliberately dominant weights give direction, then duty, then bridge
balance lexicographic priority. Ties use the unsigned SHA-256 integer of
`batch_seed:current_stratum:block_id`, then block ID. It records the measurement,
prior/new stratum, candidates, scores, priorities, selection, and reason. Given the
plan, seed, completed blocks, and voltage trace, every decision is replayable.

Hysteretic scheduler labels are operational metadata, not scientific voltage bins.
Coverage uses every measured sample and the exact frozen S002 0.5 V calculation. If
no block is eligible in the current scheduler stratum, the batch ends
`coverage_pending`. It cannot wait or drive merely to discharge the battery, and it
cannot substitute a different stratum. Voltage outside 7.00–8.49 V aborts to safe
output. Missing three analysis bins fails the gate and requires a separately planned
supplemental batch.

## Abort and retry

Every batch attempt has a unique identity. Completed phases remain immutable and are
never rerun. A failed phase gets a linked replacement attempt. Not-started and
replacement phases keep their role, original relative order, and seed-derived retry
priority. Retry membership and order use terminal status only and are frozen before
trajectory outcomes may be viewed. Choosing the best-looking attempt is forbidden.

Fault, invalid input/voltage, missed deadline, lease expiry, log failure, transition
timeout, separation failure, or the 45-minute batch deadline prevents later phases
and commands the existing safe output. Mac or SSH loss does not affect a Blue-local
batch; local orchestrator or lease loss does. Because there is no independent
motor-power watchdog, the operator remains present and able to use the cutoff even
though no interaction is required between phases.

## Fitted effective model

Profile v2 is deliberately an acceleration-domain model, not a claim that electrical
and mechanical parameters were separately identified. For each mechanical scope and
direction/bridge sector it uses

```text
d(theta)/dt = omega
d(omega)/dt = g * battery_voltage * applied_duty
              - b * omega
              - c * tanh(omega / 0.25)
```

`g` is direction-specific during DRIVE. `b` and `c` are direction-specific for
DRIVE, COAST, and BRAKE. The complete parameter vector therefore has fourteen
parameters per mechanical scope and twenty-eight total. Fixed-step RK4 at 5 ms is
the only permitted integrator.

DRIVE gain direction is the sign of applied duty. Loss direction is the sign of arm
rate at the prediction-window boundary; `|rate| < 0.5 rad/s` is excluded, so the
zero-direction boundary is never assigned. Applied bridge at the initial boundary
owns the window, and a window crossing a bridge transition is excluded with lineage.

Only the five fit groups estimate parameters. Samples below `0.5 rad/s`, invalid or
excluded intervals, and dead-zone-contaminated required state are excluded with
lineage. No interpolation is allowed. Equal cell weighting prevents a long
direction/scope/bridge segment from dominating. The frozen Huber loss, scales,
bounds, optimizer, tolerances, multistart seeds, and bootstrap seed live in the YAML.

The development group can only accept or reject the frozen candidate. It cannot
change the model, parameters, preprocessing, loss, bounds, optimizer, metrics,
thresholds, or choose a favorable attempt.

Jacobian columns are scaled by their parameter bound ranges before the condition
number is computed. Bootstrap resampling draws five complete fit groups with
replacement 1,000 times using seed 606100; two-sided 95% intervals use nearest-rank
2.5% and 97.5% endpoints. A parameter contacts a bound when its distance is at most
`1e-6` times that bound range.

Fit diagnostics use only the five fit groups. Candidate acceptance uses only the
development group, preserving it as an independent check. Metrics use the frozen
S002 greedy stable nonoverlapping windows. Cells are the
Cartesian product of plant scope, applied-duty direction, applied bridge, exact S002
voltage bin, and horizon. Windows are equal-weighted within cells and populated
cells are equal-weighted in the aggregate. Error is predicted minus measured; bias
is its mean and RMSE is the square root of mean squared error. An observed
development cell is required once it contains valid windows, and it must contain at
least eight. A voltage bin with no development observations yields
`CoveragePending`; it does not invite pooling fit data or silently passing a missing
cell. Missing required observed cells fail. The named bias threshold is the maximum
absolute cell bias across bridge and horizon as well as scope, direction, and
voltage. Angle error uses continuous unwrapped differences and every threshold
comparison is inclusive.

Candidate readiness requires all of:

- scaled Jacobian condition number no greater than `1e6`;
- finite bootstrap intervals for every parameter;
- expected gain sign in at least 95% of group-bootstrap resamples;
- no more than 20% of parameters on a bound;
- one-step arm-rate RMSE no greater than `1.5 rad/s`;
- 100 ms arm-angle RMSE no greater than `0.20 rad`;
- 100 ms arm-rate RMSE no greater than `3.0 rad/s`;
- absolute arm-rate bias no greater than `0.75 rad/s` in every populated
  scope/direction/voltage cell; and
- every required observed development cell containing at least eight nonoverlapping
  windows, with every absent voltage bin reported as `CoveragePending`.

Failure retains the rejected profile and evidence. Passing creates only an A11
candidate. It is not validation, pendulum-dynamics qualification, controller
promotion, or independent identification of torque constant, winding/driver loss,
or physical friction.

## Commands

The exact commands are stored in the YAML. Contract validation is runnable during
WS01. Calibration, dry-run, preflight, bundle validation, and qualification commands
name modules/tasks that their owning later workstreams must implement exactly; their
presence here is an interface, not evidence that implementation already exists.

```sh
PYTHONPATH=python pixi run python -m pidpendulum.s006_contracts plan
pixi run python -m pytest -q tests/data/test_s006_contracts.py
```

The golden fixture at `tests/fixtures/s006/golden_contract_v1.yaml` freezes block-ID
construction, complete-sequence digests across both batches and all seed roles, A00
orders, retry membership, metric boundaries, the first balanced selections, and
positive and negative fit-equation arithmetic. Independent implementations must
reproduce it exactly before operating on evidence.
