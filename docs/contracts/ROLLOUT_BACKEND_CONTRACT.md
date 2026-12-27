# Rollout Backend Contract

Status: S001 scalar-binary64-v1 candidate; independent freeze review pending.

This contract defines common plant-rollout meaning for scalar Python, parallel
CPU, PyTorch/MPS, MLX, Mojo/MAX, and native C++. It does not select a backend.
The S001 candidate fixture is
`tests/fixtures/rollout/scalar_binary64_v1.json`. Until S001.WS04 accepts its exact
hash and this revision, it remains a candidate rather than a frozen numerical
contract.

## Table of contents

- [1. Authority and reference](#1-authority-and-reference)
- [2. Required inputs](#2-required-inputs)
- [3. Required outputs](#3-required-outputs)
- [4. Timing and integration](#4-timing-and-integration)
- [5. Coordinates and units](#5-coordinates-and-units)
- [6. Batch, precision, and determinism](#6-batch-precision-and-determinism)
- [7. Constraints, costs, and classifications](#7-constraints-costs-and-classifications)
- [8. Conformance suite](#8-conformance-suite)
- [9. Benchmark protocol](#9-benchmark-protocol)
- [10. Backend boundaries](#10-backend-boundaries)
- [11. Scalar binary64 v1 candidate](#11-scalar-binary64-v1-candidate)

## 1. Authority and reference

The maintained scalar Python nonlinear plant is semantic reference until a
reviewed decision changes it. Reference status establishes computation of the same
declared model, not perfect physics. Physical validation remains separate.

Backends may optimize representation/execution but not equations, parameters,
motor evaluation, integration, action timing, capture logic, or costs within one
conformance class. Correct reference defects centrally and replay every backend.

## 2. Required inputs

The logical input contains:

- canonical state order: `arm_position_rad`, `pendulum_position_rad`,
  `arm_velocity_rad_s`, `pendulum_velocity_rad_s`;
- versioned SI plant and motor/driver/supply parameters;
- battery-voltage, bridge-mode, and signed-duty sequences;
- segment/control period, integration step, and duration/step count;
- objective/constraint configuration when scoring; and
- scenario identity and seed for stochastic components.

Batch dimensions precede state/time dimensions. Broadcasting is allowed only when
frozen by schema. Conformance tests reject missing voltage, parameters, timing, or
actions instead of inferring defaults.

## 3. Required outputs

As requested, return:

- states at each control boundary including time zero;
- optional fine integration states;
- applied mode/duty and modeled voltage, current, back-EMF, and torque;
- constraint/numerical-validity flags;
- capture dwell and terminal classification;
- named objective components and total; and
- backend revision, device, precision, determinism, warm-up, and timing metadata.

Never silently clip NaN, infinity, bad shapes, nonphysical parameters, or invalid
duty. Return a typed failure or declared validation error before favorable scoring.

## 4. Timing and integration

Actions are zero-order held over the control interval. Slew and bridge transitions
occur at boundaries in reference order. Voltage is held according to workload. The
integration step divides every segment exactly.

Initial state is time zero; after `N` steps of `dt`, terminal time is `N * dt`.
Capture dwell counts control boundaries, not RK stages. RK4 stages evaluate motor
torque using stage arm velocity and the held action unless revised explicitly.

## 5. Coordinates and units

Internal quantities use SI. Stored arm/pendulum positions are continuous and may be
unwrapped. Wrap only a copy when a cost/controller requests periodic error. Polarity,
encoder/measurement sign, gearing, and transforms are explicit inputs or frozen
preprocessing—not hidden backend constants.

## 6. Batch, precision, and determinism

The first class is scalar IEEE-754 binary64 with deterministic ordering. Binary32,
mixed precision, fast math, or nondeterministic kernels are separate named classes
compared against binary64 decisions.

Parallel scheduling cannot alter scenario IDs, seeds, or order. Randomness uses
explicit scenario-derived streams. A deterministic backend returns identical bytes
or documents a narrower repeatability tolerance.

## 7. Constraints, costs, and classifications

Return cost terms separately so disagreement cannot hide by cancellation. Use
identical inclusivity and dwell/reset behavior. Prediction never authorizes physical
handoff. Invalid numerics never receive favorable finite cost. Candidate ties use a
declared deterministic rule, normally lexical order after cost tolerance.

## 8. Conformance suite

Freeze vectors for downward/upright rest; positive/negative drive, brake, coast,
and slew; both directions and periodic crossings; voltage/parameter variation;
reversal sequences; boundary equality and dwell/reset; invalid shape/timing/
parameters/NaN/infinity; scalar/batch equality; and accumulating drift.

The freeze sprint declares absolute/relative tolerances by output/horizon and
decision requirements: identical critical classification and candidate ranking.
Meeting state tolerance while changing a required decision fails conformance.

## 9. Benchmark protocol

Benchmark only conforming classes on frozen single, batch, and beam/candidate
workloads. Separate compile, warm-up, transfer, execution, synchronization,
validation, memory, utilization, and end-to-end time. Report latency distributions,
not only best run, with workers/device/power/precision/dependencies recorded.

## 10. Backend boundaries

Python/Pixi owns orchestration, manifests, analysis, and reference. PyTorch/MPS or
MLX may own training/tensors. Mojo/MAX may own conforming batched dynamics, scoring,
or inference. Native C++ owns qualified Blue execution. A training backend never
becomes a Blue dependency implicitly; export requires inference contract, parity,
bounded resources, and promotion.

## 11. Scalar binary64 v1 candidate

### 11.1 Input shape and validation

One scalar scenario is a mapping with exactly these fields:

- nonempty `scenario_id`;
- `state_order` equal to the four canonical names in section 2;
- four-element finite `initial_state` in that order;
- complete finite `plant_parameters` and `motor_parameters` mappings accepted by
  the maintained scalar dataclasses;
- positive `integration_step_s` and `control_period_s`, with the control period an
  integer integration-step multiple;
- a nonempty action sequence containing explicit bridge mode, finite normalized
  requested duty, and positive battery voltage for every interval;
- positive duty `slew_rate_per_s`;
- positive inclusive capture angle/rate limits and integer dwell; and
- five nonnegative terminal objective weights.

No scalar is broadcast or defaulted. A scalar input state has shape `[4]`; ordered
batch input states have shape `[batch, 4]`. A scalar rollout state trajectory has
shape `[time, 4]`, including time zero; ordered batch rollout trajectories have
shape `[batch, time, 4]`. Batch execution must equal independent scalar execution
and preserve input ordering.

### 11.2 Boundary and slew semantics

Stored states contain time zero followed by every post-interval control boundary,
so `N` actions produce `N+1` states. At each boundary:

1. select that interval's bridge mode, requested duty, and battery voltage;
2. for DRIVE, clamp requested duty to the prior applied duty plus or minus
   `slew_rate_per_s * control_period_s`;
3. for non-DRIVE modes, require requested duty zero and apply zero immediately;
4. latch the applied action and voltage;
5. integrate one exact control interval, reevaluating motor torque at each RK4 stage
   velocity while holding action and voltage; and
6. store the resulting state and end-of-interval motor diagnostics.

The initial applied duty is zero. A DRIVE reversal therefore crosses according to
the same slew rule rather than changing sign instantaneously. Voltage may change only
at control boundaries.

### 11.3 Capture, objectives, and ties

Capture uses the shortest pendulum error relative to upright and inclusive absolute
angle, pendulum-rate, and arm-rate boundaries. Dwell examines time zero and each
stored post-interval state, resets to zero outside the box, and latches permanently
when the required consecutive boundary count is reached.

The terminal objective returns separate quadratic terms for arm position, periodic
pendulum position, arm velocity, pendulum velocity, and the sum of squared applied
duties. `total` is their sum. Critical capture classification and candidate order
are exact decisions. Candidate costs within a declared nonnegative tolerance form a
tie and use lexical candidate identity.

### 11.4 Output shape

The result contains scenario/reference identity, state/action shapes, timing,
`N+1` states, `N` applied actions, `N` interval motor diagnostic records, capture
state, named objective terms, and terminal classification. State positions remain
continuous and unwrapped. Each motor record exposes start/end modeled voltage,
current, and generalized arm torque.

### 11.5 Tolerances and derivation

The scalar generator itself must regenerate byte-identically. Future conforming
binary64 implementations use:

| Quantity | Absolute tolerance | Relative tolerance |
| --- | ---: | ---: |
| State, at most 20 boundaries | `5e-11` | `5e-12` |
| State, more than 20 boundaries | `5e-10` | `5e-12` |
| Motor diagnostics | `5e-12` | `5e-12` |
| Objective terms | `5e-10` | `5e-12` |
| Shapes, modes, classification, rank | exact | exact |

The derivation uses binary64 epsilon `2.220446049250313e-16` and a deliberately
conservative budget of 200 rounded primitive operations per RK4 substep. With 20
substeps per 5 ms boundary, 20 boundaries budget 80,000 operations; the first-order
roundoff bound `n*epsilon/(1-n*epsilon)` is approximately `1.78e-11`. The short
absolute state tolerance is about 2.8 times that bound. The 200-boundary drift case
budgets 800,000 operations, approximately `1.78e-10`, and receives the same factor
through its `5e-10` allowance. Diagnostics are interval-local algebra, so `5e-12`
exceeds their operation-count bound; terminal objectives inherit accumulated state
and summation error and use `5e-10`. The relative tolerance protects larger-magnitude
states without weakening near-zero absolute checks.

This is a pre-backend engineering bound, not a proof that all compiler transforms
are equivalent. It is fixed before accelerated results exist and is tight enough to
reject one-step timing, sign, state-order, and terminal-decision mutations by large
margins. A future precision class or tolerance change requires reviewed evidence and
fixture regeneration; exact decision requirements may not be weakened.

### 11.6 Candidate fixture coverage

The candidate includes downward/upright rest; positive/negative DRIVE; BRAKE and
COAST during signed motion; duty reversal under slew; battery and plant-parameter
variation; positive/negative periodic crossings; inclusive capture equality;
reversal sequence; 200-boundary drift; scalar/batch shape declarations; invalid
shape/timing/parameter/duty/NaN/infinity cases; and lexical cost-tie behavior.
