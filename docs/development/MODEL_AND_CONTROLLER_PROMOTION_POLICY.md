# Model and Controller Promotion Policy

Status: active policy for moving experimental results toward maintained use.

This policy separates scientific evidence from work completion. A sprint may
complete with a rejected candidate; passing simulation does not authorize hardware.

## Table of contents

- [1. Promotion ladder](#1-promotion-ladder)
- [2. Common candidate requirements](#2-common-candidate-requirements)
- [3. Model-specific gates](#3-model-specific-gates)
- [4. Planner and learned-policy gates](#4-planner-and-learned-policy-gates)
- [5. LQR and observer gates](#5-lqr-and-observer-gates)
- [6. Native and hardware gates](#6-native-and-hardware-gates)
- [7. Review, demotion, and supersession](#7-review-demotion-and-supersession)

## 1. Promotion ladder

```text
Exploratory
    -> Candidate
    -> SimulationQualified
    -> HardwareCandidate
    -> HardwareQualified
    -> Maintained
```

`Rejected` and `Superseded` can occur from any non-maintained state. Maintained
artifacts can be demoted when new evidence contradicts validity or safety.

| State | Meaning |
| --- | --- |
| `Exploratory` | Investigation; interfaces and parameters may change. |
| `Candidate` | Frozen identity, provenance, operating region, tests, and claims. |
| `SimulationQualified` | Passed synthetic, replay, robustness, and timing gates. |
| `HardwareCandidate` | Native and safety boundaries are ready for attended testing. |
| `HardwareQualified` | Passed repeated physical tests in a bounded region. |
| `Maintained` | Selected default with rollback, monitoring, and retained evidence. |

Promotion is explicit and versioned. Absence of rejection is not promotion.

## 2. Common candidate requirements

Every candidate records stable identity/configuration; purpose/type; inputs,
outputs, units, state order, sample period, and reset; fit/training datasets and
untouched validation/holdout manifests; operating region, uncertainty, assumptions,
limitations, and nonclaims; determinism/seeds; invalid and out-of-distribution
behavior; baseline and criteria; implementation revision; commands; and evidence
including contradictions.

Candidate configuration never silently replaces maintained configuration. Separate
paths and selectors preserve comparison and rollback.

## 3. Model-specific gates

### Global nonlinear and actuator models

Report independent-window prediction error at predeclared horizons, conditional
bias by direction/state/action/voltage, immediate action-ranking agreement,
uncertainty coverage, and the boundary between validated truth and qualitative
guidance. Physical claims require physical holdouts.

### Local upright models

Compare physics-linearized, empirical, and constrained fits under one state/input
contract. Evaluate stability-relevant matrices, residuals, delay/noise treatment,
cross-validation, closed-loop robustness, and physical small-signal holdouts. A
better in-sample `A,B` fit is insufficient.

### Learned residual models

A residual must improve untouched physical predictions over physics, retain bounded
outputs and known symmetries, report coverage/extrapolation, and include an ablation
showing its contribution. It cannot hide coordinate, timing, sensor, or actuator
defects that should be modeled explicitly.

## 4. Planner and learned-policy gates

A planner reports recovery, constraints, ensemble sensitivity, worst-case compute,
fixed termination, and measured-entry replay. It applies only its bounded first
segment and cannot authorize LQR handoff from prediction alone.

A learned policy also records architecture, features/history, normalization,
training code, label provenance, checkpoints, losses, aggregation, ablations,
inference precision, coverage response, and failures. Separate training,
development, synthetic validation, physical validation, and physical holdouts.

Simulation qualification requires improvement over maintained and simple baselines
without sacrificing a predeclared critical direction, energy, battery, sensor, or
uncertainty category. Aggregates cannot hide category failure.

## 5. LQR and observer gates

Record source model/design, state/input order, gains, sample period, spectral
properties, capture/exit region, actuator limits, noise/delay assumptions, and
regeneration. Pass nonlinear local simulation, sensor/observer perturbations,
direction/initial-state grids, actuator activity, disturbance rejection, timing,
and native/Python parity before hardware candidacy. Learned global dynamics do not
silently alter maintained balance gains.

## 6. Native and hardware gates

`HardwareCandidate` requires native or explicitly approved fixed inference;
reference parity; worst-case Blue timing; bounded memory/allocation; lifecycle,
lease, watchdog, invalid-sensor, timeout, and zero-output behavior; preserved
supervisor/actuator limits unless reviewed; acceptance/rollback telemetry; and an
attended documented procedure.

`HardwareQualified` requires multiple predeclared successes across claimed
directions/conditions with failures retained. One success is not qualification.
`Maintained` also requires selection rationale, default configuration, rollback,
and prior-default disposition.

## 7. Review, demotion, and supersession

Transitions at or above `SimulationQualified` receive independent review of the
exact artifact/evidence. Hardware still requires explicit user authority per
physical action; promotion grants no standing motor authority.

Contradictory evidence triggers impact review. Demote for safety violation,
uncertainty/critical-category failure, contaminated holdouts, or irreproducibility,
and name the fallback. A successor identifies predecessor, retained evidence,
invalidated assumptions, compatibility, and rollback without rewriting history.
