# EXPERIMENT-ID — Short title

Status: `Exploratory | Candidate | Qualified | Rejected | Superseded`

Policy: [Experiment Governance Policy](../development/EXPERIMENT_GOVERNANCE_POLICY.md)

## Objective and falsifiable hypothesis

State the decision informed and an outcome that rejects the hypothesis.

## Inputs and dataset custody

- Dataset manifests/hashes:
- Split roles:
- Model/calibration/controller configurations:
- External artifacts:
- Exclusions fixed before execution:

## Method

- Backend/device/precision:
- State order, units, and timing:
- Scenario distribution and uncertainty:
- Seed/sub-seed derivation:
- Resource and termination bounds:

## Expected outputs

Label each path authoritative, retained evidence, generated view, or disposable.

## Predeclared acceptance and rejection criteria

| Metric/obligation | Population | Pass condition | Failure consequence |
| --- | --- | --- | --- |
|  |  |  |  |

## Negative, mutation, and parity tests

Cover leakage, substitution, signs/units/timing, invalid inputs, favorable failure
classification, and backend disagreement.

## Claims and nonclaims

### A pass may support

-

### This experiment does not establish

-

## Reproduction and validation commands

```sh
# exact commands
```

## Results

Complete after execution. Preserve failures, contradictions, inconclusive outcomes,
and exclusions with reasons.

## Decision and promotion consequence

Record `Accept`, `Reject`, `Revise`, or `Supersede`, required reviewer, affected
candidate/configuration, and unblocked work. Do not weaken criteria silently.

An experiment marked `Qualified` establishes only that this experiment passed its
declared evidence contract. For example, a qualified backend-parity experiment may
support a separate promotion record moving that backend to `SimulationQualified`;
it does not perform that promotion automatically.
