# Experiment Governance Policy

Status: active policy for modeling, optimization, training, and benchmarks.

This policy makes significant experiments reproducible without imposing formal
process on every exploratory plot or local calculation.

## Table of contents

- [1. Applicability](#1-applicability)
- [2. Experiment states](#2-experiment-states)
- [3. Required specification](#3-required-specification)
- [4. Execution and provenance](#4-execution-and-provenance)
- [5. Evidence, claims, and nonclaims](#5-evidence-claims-and-nonclaims)
- [6. Reproduction and generated artifacts](#6-reproduction-and-generated-artifacts)
- [7. Backend and benchmark experiments](#7-backend-and-benchmark-experiments)
- [8. Review, rejection, and supersession](#8-review-rejection-and-supersession)

## 1. Applicability

A maintained specification is required when results will fit/select physical
parameters or model structure; choose a backend or numerical method; optimize a
trajectory/controller; train or evaluate a learned component; establish accuracy,
robustness, or timing; or support promotion.

Ad hoc exploration is allowed when outputs are disposable and uncited as candidate
evidence. Promotion requires reconstruction through a declared experiment; do not
invent missing provenance retroactively.

## 2. Experiment states

| State | Meaning |
| --- | --- |
| `Exploratory` | Freely changeable and not promotion evidence. |
| `Candidate` | Frozen specification, splits, criteria, and retained result bundle. |
| `Qualified` | Passed declared independent evidence and applicable promotion gate. |
| `Rejected` | Failed or demonstrated an unsuitable approach; evidence retained. |
| `Superseded` | Replaced by a named experiment with relationship explained. |

Qualification is bounded to declared claims and does not automatically qualify a
model, controller, backend, or hardware profile.

For example, `Qualified` on a backend parity experiment means that experiment met
its frozen parity criteria. Moving the backend to `SimulationQualified` requires a
separate promotion record applying all backend and candidate gates.

## 3. Required specification

Candidate experiments use the
[experiment template](../templates/EXPERIMENT_SPEC_TEMPLATE.md) and predeclare:

- stable identity, revision, objective, and falsifiable hypothesis;
- input datasets, split roles, hashes, and exclusions;
- model, calibration, controller, and backend configurations;
- state order, units, precision, timing, and seed derivation;
- method, scenario distribution, uncertainty, and resource bounds;
- authoritative/generated outputs;
- metrics and numeric acceptance/rejection criteria;
- negative, mutation, parity, and failure tests;
- supported claims and explicit nonclaims; and
- exact reproduction and validation commands.

Criteria are not weakened after observing results. Changed criteria create a new
revision, and prior outcomes become development evidence where relevant.

## 4. Execution and provenance

Every retained run records repository/diff identity, experiment/configuration and
dataset hashes, backend/device/OS/dependency versions, seeds, precision, compiler
options, workers, resource bounds, termination, output hashes, deviations,
exclusions, failures, and retries.

Parallel scheduling cannot change scenario identity, seeds, ordering, or meaning.
Failed and partial runs remain distinguishable. A retry has a new run identity and
links to its predecessor.

## 5. Evidence, claims, and nonclaims

Retain supporting, contradicting, negative, inconclusive, and unavailable evidence.
Aggregate rates do not conceal direction, energy, model member, dataset, or
run-specific failures. Conclusions state population, variability, baseline,
physical/synthetic origin, supported claim, and nonclaims.

A simulation pass is not physical proof. A faster backend is not selected until
conformance and maintenance cost are considered. In-sample accuracy is not
validation evidence.

## 6. Reproduction and generated artifacts

Large outputs live in ignored `results/` or `build/`. Git retains specifications,
schemas, compact reviewed reports, small test vectors, and promoted configurations.
A generated report identifies command, inputs, code revision, and hashes; correct
the source/generator rather than editing it as authority.

Reproduction means a clean environment can validate inputs and regenerate the
material result, or externally retained raw bytes are hash-identified and their
derivation is reproducible. Hardware measurements need reproducible procedures and
statistical comparisons, not byte-identical outcomes.

## 7. Backend and benchmark experiments

Comparisons obey the [Rollout Backend Contract](../contracts/ROLLOUT_BACKEND_CONTRACT.md).
Conformance precedes performance. Freeze workload, inputs, precision, integration,
warm-up, and output validation. Report compilation, warm-up, single latency,
batched/beam throughput, transfers, memory, utilization, repeatability, numeric
error, decision changes, and implementation/dependency complexity.

Discarding incorrect outputs is not optimization. Fast math, reduced precision, or
changed integration require a named conformance class and decision-level evidence.

## 8. Review, rejection, and supersession

Promotion evidence gets independent review; exploration needs self-review only.
Review checks custody, criteria freeze, reproduction, numeric validity, negative
evidence, claim bounds, and report consistency. Rejected experiments remain when
they constrain future choices. A successor states what changed and which prior
evidence remains valid.
