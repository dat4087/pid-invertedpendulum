# Model Identification, Predictive Control, and Learning Plan

Status: active strategy and promotion-gate plan. This document defines how
physical evidence becomes a model, how models support swing-up/capture and
upright control, and how offline optimization or learned components may be
qualified. It does not authorize a powered test or deployment.

Concrete measurements and test procedures belong in the
[characterization plan](CHARACTERIZATION_PLAN.md). Adopted software and control
boundaries belong in the
[simulator and controller architecture](SIMULATOR_AND_CONTROLLER_ARCHITECTURE.md).
Delivery sequencing belongs in the [implementation plan](IMPLEMENTATION_PLAN.md),
and physical execution gates remain in the [bring-up guide](BRINGUP.md).
Execution follows the [work planning](development/WORK_PLANNING_POLICY.md),
[experiment governance](development/EXPERIMENT_GOVERNANCE_POLICY.md),
[dataset custody](development/DATASET_CUSTODY_AND_HOLDOUT_POLICY.md), and
[model/controller promotion](development/MODEL_AND_CONTROLLER_PROMOTION_POLICY.md)
policies. Parallel backends conform to the
[rollout backend contract](contracts/ROLLOUT_BACKEND_CONTRACT.md).

## Table of contents

- [1. Purpose and current conclusion](#1-purpose-and-current-conclusion)
- [2. Governing principles](#2-governing-principles)
- [3. Parallel workstreams](#3-parallel-workstreams)
- [4. Evidence and dataset contract](#4-evidence-and-dataset-contract)
- [5. Model hierarchy](#5-model-hierarchy)
- [6. Identification and residual analysis](#6-identification-and-residual-analysis)
- [7. Controller-development path](#7-controller-development-path)
- [8. Offline compute and backend strategy](#8-offline-compute-and-backend-strategy)
- [9. Validation and promotion gates](#9-validation-and-promotion-gates)
- [10. Planned delivery slices](#10-planned-delivery-slices)
- [11. Risks and stopping rules](#11-risks-and-stopping-rules)
- [12. Required artifacts and ownership](#12-required-artifacts-and-ownership)

## 1. Purpose and current conclusion

The present physics model is useful for mechanism reasoning, local controller
design, and short-horizon candidate evaluation. Direction-paired coast data
support improved inertia estimates, and the candidate model improves predictions
over approximately 100--300 ms. Errors grow materially by 500 ms, while useful
capture maneuvers often last 0.6--1.3 seconds. The model is therefore not yet a
sufficient sole source for a large synthetic controller-training campaign.

Offline optimization nevertheless finds capture trajectories for every measured
entry tested and finds common trajectories across nominal and +/-10% pendulum
inertia. This establishes modeled reachability and adequate candidate actuator
authority. The unresolved problem is producing a feedback policy that remains
reliable under measured state variation and model mismatch. Memoryless trajectory
libraries, simple history embeddings, and a 200 ms bounded predictive search have
not passed their recovery and timing gates.

The strategy is consequently to improve and falsify the model while building the
offline experiment framework in parallel. Large-scale optimization or neural
training begins only after independent physical logs demonstrate adequate
short-horizon action prediction.

## 2. Governing principles

1. **Physical holdouts are authoritative.** Whole hardware runs are reserved
   before fitting and are never used for model selection, normalization, policy
   training, or threshold tuning.
2. **Apparent randomness is treated as hidden structure first.** Battery sag,
   direction, temperature, estimator delay, friction, sensor validity, and recent
   action history are investigated before residuals are declared stochastic.
3. **Models have explicit operating regions.** Global swing-up dynamics, local
   upright dynamics, sensors, and actuators may use different identified models
   joined by shared coordinates and provenance.
4. **Receding-horizon correction limits error accumulation, not immediate bias.**
   A planner may reset from the estimated state every 50--100 ms, but the executed
   first segment must still be predicted and ranked reliably.
5. **Learn the smallest unexplained component.** Prefer physical parameters,
   structured friction/deadband terms, or a locally identified linear model before
   introducing a neural residual. Do not learn known geometry or gravity from
   scratch without evidence that the physical structure is inadequate.
6. **Simulation evidence cannot authorize hardware.** Generated trajectories,
   learned policies, and Monte Carlo results remain offline artifacts until native
   runtime, timing, safety, replay, and attended physical gates pass.
7. **Reproducibility outranks throughput.** Every parallel or accelerated result
   records seeds, input hashes, model/configuration identifiers, backend, numeric
   precision, software versions, and deterministic-replay status.

## 3. Parallel workstreams

### 3.1 Hardware data and model validation

This workstream designs contiguous, repeatable experiments that excite the
relationships most important to immediate action selection. It collects both
directions, multiple duty and battery conditions, reversals, speeds, and pendulum
phases. Exact applied action and measured battery voltage are logged alongside raw
sensors, estimator state, validity, timing, lifecycle phase, and faults.

The initial goal is not another fitted controller. It is an independently
validated map of prediction error versus horizon, state, action, direction, and
operating condition. Specific physical procedures and acceptance criteria are
added to the characterization plan before execution.

### 3.2 Offline experiment and compute framework

This workstream can proceed using existing logs and synthetic scenarios. It owns:

- versioned dataset loading and validation;
- deterministic scenario generation and uncertainty sampling;
- batched model rollout through interchangeable backends;
- parallel optimization and structured beam-search experiments;
- residual-model and policy-training datasets;
- closed-loop Monte Carlo evaluation; and
- benchmark reports covering agreement, throughput, memory, and determinism.

The framework must not embed assumptions about how a particular hardware test
was launched. New result bundles enter through the evidence contract in section 4.

### 3.3 Integration boundary

The two workstreams meet only through immutable result bundles and versioned
model/configuration artifacts:

```text
physical experiment -> immutable records -> validation/identification
                                             |
synthetic scenarios -> offline framework ----+-> candidate model/controller
                                                   |
                                      held-out replay and qualification
```

This permits infrastructure development without treating synthetic evidence as
physical validation, and permits new hardware data to invalidate an offline model
without rewriting the experiment runner.

## 4. Evidence and dataset contract

The canonical sample stream must be sufficient to reconstruct what the controller
knew and what the actuator received. At minimum, each record contains:

- monotonic and experiment-relative timestamps;
- raw encoder and ADC observations plus validity/dead-zone status;
- estimated unwrapped arm and pendulum positions and rates;
- estimator prediction, correction, innovation, and gate status when available;
- requested and applied bridge mode, duty, voltage, slew limiting, and saturation;
- measured battery voltage and its sample age;
- runtime lifecycle state, controller phase, deadline/skip state, lease, and fault;
- calibration, plant, controller, experiment, and binary identifiers; and
- anonymous hardware-unit and run identifiers without personal information.

Each result bundle follows the characterization plan's immutable layout and adds
a machine-readable split designation: `fit`, `development`, `validation`, or
`holdout`. A parent dataset manifest lists bundle hashes, exclusions, coordinate
conventions, units, sample rate, resampling method, and synchronization error.
Derived windows retain source record indices so every training example and error
metric can be traced back to raw evidence.

Large raw data does not belong in Git history. Git stores schemas, compact reviewed
reports, characterized configurations, and cryptographic identifiers for the
external archive. Generated local data remains under ignored `results/` or
`build/` paths.

## 5. Model hierarchy

### 5.1 Shared physical foundation

All models share SI coordinates, mechanism geometry, mass properties, motor and
driver conventions, battery voltage, actuator limits, sensor calibration, and
timing. Shared parameters have one versioned source and uncertainty; controller
code does not duplicate them.

### 5.2 Global nonlinear model

The Furuta-pendulum model supports swing-up, capture, broad excitation, trajectory
optimization, and nonlinear predictive evaluation. It includes motor/back-EMF,
gravity, coupled inertia, friction/losses, duty slew, supply effects, sensing, and
delay to the extent justified by data. Its valid horizon and operating envelope
are reported rather than assumed.

### 5.3 Local upright model

LQR and its observer use a discrete local model

\[
x_{k+1}=A x_k+B u_k+w_k, \qquad y_k=C x_k+v_k.
\]

Three versions are compared:

1. linearization of the characterized nonlinear physics model;
2. an empirical small-signal fit from upright hardware data; and
3. a constrained empirical fit regularized toward the physical linearization.

Disagreement is a diagnostic result, not a reason to select the model with the
best in-sample fit. Candidate matrices, sample period, state definition, input
units, delay treatment, residual covariance, fit data, and holdouts are versioned.
New LQR/observer gains require the existing robustness and physical promotion
process; a learned global model does not silently alter balance gains.

### 5.4 Sensor and actuator submodels

Sensor wrap/dead-zone behavior, quantization, estimator delay, motor deadband,
direction-dependent friction, back-EMF, driver loss, and battery sag are modeled
and validated separately where possible. This helps distinguish plant error from
observation or actuation error and avoids asking a single black-box model to absorb
incompatible mechanisms.

### 5.5 Optional learned residual

If structured corrections leave repeatable state/action-dependent residuals, a
small learned model may estimate only the unexplained increment:

\[
x_{k+1}=f_{physics}(x_k,u_k,p)+r_{learned}(x_k,u_k,h_k).
\]

Here `p` contains measured/identified parameters and `h_k` is bounded recent
history. The residual has explicit output limits, confidence/coverage reporting,
and an uncertainty model. This is a hybrid physics-plus-residual model, not a
conventional physics-informed neural network solving the governing equations.
It is accepted only if it improves untouched physical logs without degrading
extrapolation checks or violating known symmetries and conservation behavior.

## 6. Identification and residual analysis

For each candidate model, replay begins from measured state and applies the exact
logged bridge action and battery voltage. Independent prediction windows are
reset throughout each run so long-horizon drift does not conceal immediate bias.
Reports include 50, 100, 200, 300, 500, and 1,000 ms horizons where data permit.

Metrics include bias, RMSE, robust percentiles, sign/ranking agreement between
candidate actions, capture-set classification, and uncertainty coverage for all
four state components. Residuals are stratified against:

- direction and bridge mode;
- duty, estimated motor voltage, speed, and reversal age;
- battery voltage and observed sag;
- pendulum angle, energy, rate, and sensor-validity state;
- arm position/rate and recent acceleration;
- experiment/run and acquisition order; and
- elapsed powered time as a temperature proxy.

A visually noisy residual is not evidence of randomness. Correlation, conditional
bias, direction asymmetry, run clustering, and autocorrelation must be examined.
Unexplained but repeatable structure creates a new identification hypothesis and
holdout experiment. Parameter uncertainty is derived from physical evidence and
fit sensitivity, not chosen solely to make Monte Carlo testing difficult.

## 7. Controller-development path

### 7.1 Receding-horizon capture

The 200 Hz native loop continues state estimation, safety checks, action slew,
and actuator output. A predictive planner may update every 50--100 ms, reset its
model from the newest accepted state estimate, and provide only the next bounded
command segment. LQR handoff depends on measured/estimated admission conditions,
never solely on a predicted terminal state.

A longer structured beam search is the next algorithmic candidate. It should use
approximately 100 ms segments over a 0.5--1.5 second planning horizon, retain a
fixed number of best partial sequences, evaluate a plant uncertainty ensemble,
and publish worst-case timing and node counts. A short validated horizon can be
combined with an independently qualified terminal-value approximation, but an
unvalidated distant prediction must not dominate the executed first move.

### 7.2 Offline expert and policy compression

If online planning misses the deadline, the robust optimizer can generate expert
state/history/action examples across a predeclared scenario distribution. A small
MLP, recurrent model, or other fixed-size policy may approximate those decisions.
Training uses dataset aggregation: closed-loop policy failures are re-solved by
the expert and added to development data without touching physical holdouts.

Policy inputs may include periodic angle, unwrapped arm displacement, rates,
battery voltage, estimator validity, recent actions, and bounded history. Policy
outputs remain requests subject to the native lifecycle, slew, saturation, and
safety layers. Exported inference must be allocation-free, deterministic, bounded,
and numerically cross-checked against its training runtime.

### 7.3 LQR and observer refinement

Small-signal upright identification proceeds separately from energetic capture
identification. Candidate `A`, `B`, noise, and delay models regenerate LQR and
observer designs offline. Physics-derived and empirical designs are compared by
stability margins, uncertainty sweeps, actuator activity, estimator innovation,
disturbance rejection, and physical holdouts. Learned residuals are not inserted
directly into the 200 Hz balance loop unless a later explicit architecture and
stability case authorize that change.

## 8. Offline compute and backend strategy

The Mac development host is used for parallel dataset generation, optimization,
training, and Monte Carlo evaluation. CPU workers operate on independent scenarios
with deterministic per-scenario seeds; worker count is configurable and never
changes scenario identity or result ordering.

Python/Pixi remains the orchestration and reference environment. Candidate
accelerated backends must implement the same batched rollout contract and match
the scalar reference within declared tolerances. Initial comparisons include:

- multiprocessing/vectorized NumPy or compiled native CPU rollouts;
- PyTorch MPS or MLX for neural training and batched tensor experiments; and
- a contained Mojo/MAX prototype for batched CPU/GPU dynamics and scoring.

Mojo/MAX is not adopted wholesale. The prototype must demonstrate numerical
agreement, deterministic behavior, useful speedup, maintainable integration, and
correct operation on the available Apple-silicon/Metal toolchain. MAX is primarily
an inference/model platform rather than a nonlinear-control optimizer; the project
must still implement plant rollout, constraints, cost, and search. The final Blue
controller remains native C/C++ or a compact explicitly exported inference kernel,
not a dependency on the Mac training platform.

Backend benchmarks report warm-up separately, wall time, scenarios/second,
candidate transitions/second, CPU/GPU utilization, peak memory, precision, and
numeric error. Faster execution cannot relax physical-model validation gates.

## 9. Validation and promotion gates

### 9.1 Model gate

Before mass expert generation, the candidate model must on untouched physical
runs:

- show errors comfortably below capture margins at the replanning interval;
- avoid material direction-, phase-, voltage-, or action-dependent bias;
- rank immediate candidate actions consistently enough for control decisions;
- provide uncertainty intervals with measured coverage; and
- document where prediction becomes guidance rather than validated truth.

Numerical thresholds are established in the characterization plan before new
data are examined. Accurate 1.5-second open-loop state prediction is not required
if replanning is reliable, but accurate immediate action ranking is required.

### 9.2 Planner or learned-policy gate

A candidate must pass development, independent synthetic uncertainty, and
untouched measured-entry suites; retain both directions and energy levels; meet
the intended planner and 200 Hz runtime deadlines with margin; and produce bounded
actions under invalid sensors, model disagreement, and out-of-distribution inputs.
Comparison includes the maintained controller and simple baselines, not only the
previous experimental candidate.

### 9.3 Native and hardware gate

Promotion requires Python/native numerical parity, deterministic replay, sanitizer
and timing tests, unchanged supervisor authority, safe reset/timeout behavior,
versioned configuration, reviewed telemetry, and an attended incremental physical
qualification. Hardware results return to the immutable dataset and may invalidate
the model or policy. One successful run is evidence, not qualification.

## 10. Planned delivery slices

1. **Dataset contract:** define and validate bundle manifests, split metadata,
   provenance hashes, and source-record indexing for existing logs.
2. **Residual baseline:** generate horizon-stratified reports on all existing
   powered capture/coast evidence and identify missing logged variables.
3. **Physical experiment design:** add contiguous bidirectional excitation and
   upright small-signal procedures with predeclared holdouts and gates.
4. **Parallel reference runner:** execute deterministic scenario batches across
   CPU workers and prove equality with serial ordering/results.
5. **Backend benchmark:** compare reference CPU, vectorized/compiled alternatives,
   and one Mojo/MAX batched-rollout prototype on this mechanism.
6. **Model revision:** fit only supported physical or structured residual terms,
   freeze the candidate, and evaluate untouched physical runs.
7. **Structured planner:** implement fixed-budget beam search and evaluate recovery,
   robustness, and timing without Blue integration.
8. **Optional learned compression:** generate a broad expert dataset, train a small
   policy/value model, aggregate failures, and retain final untouched suites.
9. **Local upright identification:** compare physics-linearized, empirical, and
   constrained `A,B` models and regenerate LQR/observer candidates separately.
10. **Native qualification:** port only a candidate that has passed the preceding
    gates, then follow the existing staged physical process.

Slices 1--5 and physical experiment preparation may proceed in parallel. Slices
7--10 depend on the corresponding model and evidence gates, not merely completion
of code.

## 11. Risks and stopping rules

| Risk | Detection | Response or stopping rule |
| --- | --- | --- |
| Simulator exploitation | Synthetic success but physical replay/action ranking fails | Stop policy scaling; revise identification or uncertainty model |
| Hidden run condition | Residuals cluster by direction, voltage, time, or run | Log/model the condition; do not relabel it random noise |
| Holdout leakage | A holdout affects fitting, normalization, architecture, or thresholds | Retire it from holdout status and designate a new untouched run |
| Long-horizon model drift | Error grows beyond the validated horizon | Replan sooner, add uncertainty/terminal value, or reject long open-loop use |
| Search misses deadline | Worst-case planner time exceeds its fixed budget | Reduce/fix node budget, compile/accelerate, or compress policy; never skip safety |
| Learned policy leaves coverage | Distance/uncertainty gate exceeds training support | Fall back to qualified controller behavior or abort capture safely |
| Backend numeric divergence | Accelerated rollout changes decisions beyond tolerance | Block backend use until parity is restored |
| Complexity without evidence | New learned component does not improve physical holdouts | Remove it and retain the simpler qualified model |

## 12. Required artifacts and ownership

| Artifact | Authoritative location |
| --- | --- |
| Strategy, model roles, learning and compute gates | This document |
| Physical procedure, predeclared criteria, measurements, residual results | `docs/CHARACTERIZATION_PLAN.md` |
| Adopted runtime boundaries, contracts, state machines, safety ownership | `docs/SIMULATOR_AND_CONTROLLER_ARCHITECTURE.md` |
| Phase sequencing and completion gates | `docs/IMPLEMENTATION_PLAN.md` |
| Reproducible Blue setup and attended execution procedure | `docs/BRINGUP.md` |
| Dataset/config schemas | Versioned files under `config/schemas/` |
| Characterized parameters and uncertainty | Versioned files under `config/plant/` and `config/calibration/` |
| Compact reviewed design/validation reports | Versioned configuration or documentation reports |
| Raw and generated results | Ignored `results/` and `build/`, with external archive hashes where retained |
| Sprint/workstream plans and canonical agent prompts | `development/sprints/` |
| Experiment, dataset, and promotion rules | `docs/development/` policies |
| Cross-backend rollout meaning and conformance | `docs/contracts/ROLLOUT_BACKEND_CONTRACT.md` |

Any accepted decision is summarized in the architecture document. Any executed
physical test is recorded in the characterization ledger. This plan retains
rejected experiments when they constrain future choices, but it does not turn a
proposal into deployed architecture merely by documenting it.
