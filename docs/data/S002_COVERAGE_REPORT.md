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

| Regime / plant scope | 5 ms windows / groups | 100 ms windows / groups | Direction groups (−/+) | Measured voltage sequences | Initial voltage bins | Outcome |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| Motor/arm, pendulum detached | 525,243 / 4 | 26,145 / 4 | 4 / 4 | 100% | 4 | Failed |
| Motor/arm, pendulum restrained | 15,259 / 3 | 762 / 3 | 0 / 0 | 100% | 1 | Failed |
| Swing-up, pendulum attached | 379 / 2 | 10 / 2 | 0 / 0 | 100% | 1 | Failed |
| Capture, pendulum attached | 0 / 0 | 0 / 0 | 0 / 0 | No windows | 0 | Failed |
| Balance, pendulum attached | 0 / 0 | 0 / 0 | 0 / 0 | No windows | 0 | Failed |

The detached motor/arm slice easily exceeds the 100-window threshold and contains
both applied-duty directions, but its many files collapse to only four independent
groups, below the required five. Restrained evidence has three independent groups
and only zero duty. Swing-up has only two groups, just ten valid 100 ms windows, and
no nonzero applied-duty direction in retained valid windows. Capture and balance
have no valid windows under the frozen lineage and estimator-validity rules.

## Why every tuple fails

Two fundamental limitations affect every decision:

1. No telemetry source binds the complete physical-parameter vector to the run.
   This is a missing causal input, even when plausible global model parameters exist
   elsewhere in the repository.
2. Every scope has fewer than the required five independent acquisition groups.

All sources also lack calibration identities. The four SI outputs therefore fail
calibration. Raw `arm_count_delta` and `pendulum_adc_delta` retain the permitted
`uncalibrated-raw-coordinate-only` scope, but still fail physical-parameter and
independent-group gates; they are not reported as reduced passes.

Revision 2 recovered the evidence that was present in raw JSONL logs but omitted
from the first compact audit. Every retained motor/arm and swing-up window has
valid measured battery voltage across its complete history and horizon. Exact raw
missingness is 0% in all detached and restrained motor/arm groups, so those gates
now pass. This confirms that lack of battery-voltage data was not the reason the
motor/arm evidence failed qualification.

The attached swing-up groups still have roughly 47% raw-contract missingness across
all scheduled group samples, even though the small retained valid-window subset has
complete voltage. Calibrated-SI missingness is about 25% for motor/arm groups and
59% for swing-up groups, consistent with unavailable or invalid four-state fields.

Additional failures remain visible per tuple:

- insufficient windows for attached 100 ms swing-up, capture, and balance slices;
- missing direction and action-bin coverage for swing-up/capture and for
  restrained evidence;
- inadequate diagnostic voltage-bin breadth outside detached motor/arm evidence;
- missingness and timing failures for attached evidence or scopes with no evidence;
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
assumed voltage as measured sequence coverage, exercise exact missingness and timing
threshold edges, preserve raw/calibrated scope, and block reuse under a changed
protocol.

## Nonclaims and WS05 handoff

High window count does not establish independent excitation or identifiability. A
failed existing-data qualification does not show that physics-plus-residual
modeling is infeasible; it identifies the evidence that must be acquired or bound
more carefully. No neural model, architecture, physics revision, controller,
hardware procedure, or final sprint disposition is selected here.

WS05 should convert each failure into ranked acquisition requirements and stopping
rules, explicitly bind calibration and physical parameters, retain the recovered
full-horizon voltage/validity provenance, and reserve newly acquired independent
groups as an untouched holdout before their outcomes are inspected.

## Revision 2 recovery replay

The frozen protocol and thresholds did not change. WS03 revision 2 recovered
complete voltage-sequence validity and exact missingness from the same immutable
source hashes, and WS04 was replayed in full. The result remains 60 failed tuples,
but `voltage-provenance` failures fall from 60 to 24 (only empty capture/balance
claims), while `missingness` failures fall from 60 to 52. Most importantly, raw
detached/restrained motor evidence now passes both recovered gates.
