# S002 physical dataset coverage and qualification

Status: candidate WS04 decision; WS05 owns the final sprint disposition and
experiment plan.

## Result

Applying the WS02-frozen protocol to the committed WS03 artifact produces 60 exact
decisions: five regime/plant-scope combinations, two prediction horizons, and six
individual output coordinates. All 60 decisions are `failed`; there are no
qualified or reduced passing tuples.

This is not a judgment that the physical runs have no value. The archive contains a
large amount of useful motor/arm data. It means the existing inspected evidence
cannot support the complete frozen causal, provenance, grouping, calibration,
quality, and validation contract required for S003 training claims.

The machine-readable authority is
[`config/datasets/s002_qualification_summary.yaml`](../../config/datasets/s002_qualification_summary.yaml).
It is bound to protocol canonical SHA-256
`cd50f54f1b7d907e66ccf333783039a735f355771d7db6a62333c0067d057986`
and records the exact WS03 artifact byte hash.

## Coverage by physical scope

Counts are nonoverlapping candidate windows. Independent evidence is counted by
related acquisition group, never by file or window count.

| Regime / plant scope | 5 ms windows / groups | 100 ms windows / groups | Direction groups (−/+) | Diagnostic initial voltage bins | Outcome |
| --- | ---: | ---: | ---: | ---: | --- |
| Motor/arm, pendulum detached | 525,243 / 4 | 26,145 / 4 | 4 / 4 | 4 | Failed |
| Motor/arm, pendulum restrained | 15,259 / 3 | 762 / 3 | 0 / 0 | 1 | Failed |
| Swing-up, pendulum attached | 379 / 2 | 10 / 2 | 0 / 0 | 1 | Failed |
| Capture, pendulum attached | 0 / 0 | 0 / 0 | 0 / 0 | 0 | Failed |
| Balance, pendulum attached | 0 / 0 | 0 / 0 | 0 / 0 | 0 | Failed |

The detached motor/arm slice easily exceeds the 100-window threshold and contains
both applied-duty directions, but its many files collapse to only four independent
groups, below the required five. Restrained evidence has three independent groups
and only zero duty. Swing-up has only two groups, just ten valid 100 ms windows, and
no nonzero applied-duty direction in retained valid windows. Capture and balance
have no valid windows under the frozen lineage and estimator-validity rules.

## Why every tuple fails

Three unavailable evidence categories affect every decision:

1. No telemetry source binds the complete physical-parameter vector to the run.
   This is a missing causal input, even when plausible global model parameters exist
   elsewhere in the repository.
2. WS03 records measured-voltage categories at the initial boundary, not measured
   provenance for every history and horizon sample. Initial voltage bins are useful
   diagnostics but cannot satisfy the required voltage-sequence claim.
3. Field counts and traceable exclusions do not provide the exact invalid/missing
   required-sample numerator per related group. The frozen 1% missingness gate is
   therefore unavailable rather than presumed to pass.

All sources also lack calibration identities. The four SI outputs therefore fail
calibration. Raw `arm_count_delta` and `pendulum_adc_delta` retain the permitted
`uncalibrated-raw-coordinate-only` scope, but still fail the causal-input,
voltage-sequence, missingness, and applicable group/coverage gates; they are not
reported as reduced passes.

Additional failures remain visible per tuple:

- fewer than five independent groups in every physical scope;
- insufficient windows for attached 100 ms swing-up, capture, and balance slices;
- missing direction and action-bin coverage for swing-up/capture and for
  restrained evidence;
- inadequate diagnostic voltage-bin breadth outside detached motor/arm evidence;
- timing failures for attached evidence or scopes with no timing evidence; and
- no validation-role group for most physical scopes under the one global,
  leakage-safe group assignment.

## Existing-data split assignments

Nine groups contain retained candidate windows and receive one deterministic role:
seven `fit`, one `development`, and one `validation`. Fourteen groups with no
retained candidate windows are `excluded`. Every group remains `inspected`; no
existing group is or may become an untouched holdout. A group never spans roles.

These assignments are custody metadata, not permission to train on failed evidence.
WS05 may use the exact failures to design new acquisitions and preallocate future
untouched holdout groups, but it may not reinterpret a failed tuple as passing.

## Reproduction and tests

```sh
PYTHONPATH=python pixi run python -m pidpendulum.dataset_qualification.coverage
pixi run python -m pytest -q tests/data/test_dataset_coverage.py
pixi run check-docs
pixi run check
```

The tests reproduce the committed summary, validate all 60 decision tuples, protect
group indivisibility, reject window count as a substitute for group count, reject
initial or assumed voltage as measured sequence coverage, exercise exact threshold
edges, preserve raw/calibrated scope, and block reuse under a changed protocol.

## Nonclaims and WS05 handoff

High window count does not establish independent excitation or identifiability. A
failed existing-data qualification does not show that physics-plus-residual
modeling is infeasible; it identifies the evidence that must be acquired or bound
more carefully. No neural model, architecture, physics revision, controller,
hardware procedure, or final sprint disposition is selected here.

WS05 should convert each failure into ranked acquisition requirements and stopping
rules, explicitly bind calibration and physical parameters, record full-horizon
voltage/validity provenance, and reserve newly acquired independent groups as an
untouched holdout before their outcomes are inspected.
