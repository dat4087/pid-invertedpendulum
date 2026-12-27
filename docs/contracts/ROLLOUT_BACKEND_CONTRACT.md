# Rollout Backend Contract

Status: proposed contract to freeze before parallel backend implementation.

This contract defines common plant-rollout meaning for scalar Python, parallel
CPU, PyTorch/MPS, MLX, Mojo/MAX, and native C++. It does not select a backend.
Until vectors/tolerances are frozen by a sprint, it is a design boundary rather
than a qualified numerical contract.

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
