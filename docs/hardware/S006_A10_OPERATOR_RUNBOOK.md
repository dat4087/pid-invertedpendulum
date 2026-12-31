# S006 A10 operator runbook

This runbook describes the reviewed A10 tooling boundary and its output-disabled
dry run. It does **not** authorize or provide a powered command. Physical A10 work
belongs to S006.WS05 and requires separate authorization for each named batch.

## Contents

- [Safety and authority](#safety-and-authority)
- [What the dry run proves](#what-the-dry-run-proves)
- [Mac dry-run commands](#mac-dry-run-commands)
- [Preflight contract](#preflight-contract)
- [Future attended batch sequence](#future-attended-batch-sequence)
- [Beeps, countdown, and abort behavior](#beeps-countdown-and-abort-behavior)
- [Phase separation and calibration](#phase-separation-and-calibration)
- [Failure, interruption, and retry](#failure-interruption-and-retry)
- [Evidence validation](#evidence-validation)
- [Known limitations](#known-limitations)

## Safety and authority

The WS04 recipe uses `structural-no-output-v1`. Its implementation has no motor
device or native powered-runtime adapter and rejects any duty other than zero or
bridge state other than `standby`. Dry-run telemetry must contain zero applied duty
and `standby` for every sample. A successful dry run is software evidence only.

The frozen plan retains the acknowledgment
`i-confirm-attended-connected-test-without-independent-watchdog`. It means a future
powered batch must be attended by an operator able to use the cutoff because the
motor-power path has no independent watchdog-controlled disconnect. It does not
grant standing authority, permit physical absence, or replace the fuse and cutoff.

Do not connect this dry-run command to a motor backend. The battery state is
irrelevant to the synthetic dry run. No step in this document asks the operator to
connect it.

## What the dry run proves

The dry run creates two compound batch structures, each containing six independently
initialized phases. It verifies:

- frozen group roles, counterbalanced phase order, action IDs, seeds, and priorities;
- all directions, four absolute-duty bins, coast/brake terminal modes, and three
  repetitions in the planned action set;
- measured-voltage scheduler decisions and complete decision records;
- 10 seconds of zero-output samples at 200 Hz, including the final two-second
  settled window below `0.05 rad/s`;
- a distinct process, lease generation, state token, manifest, and log per phase;
- closed-file hashes and an unbroken predecessor chain;
- safe batch abortion, immutable partial evidence, and deterministic retry order;
- fresh calibration-instance binding after pendulum attachment; and
- local lease expiry that does not depend on the Mac or SSH connection.

Synthetic voltage does not qualify physical voltage coverage, and zero-output
records do not qualify motor response, timing on the Blue, or parameter accuracy.

## Mac dry-run commands

From the repository root, validate the frozen plan and execute both dry batches:

```sh
PYTHONPATH=python pixi run python -m pidpendulum.s006_contracts plan
PYTHONPATH=python pixi run python -m pidpendulum.s006_acquisition dry-run \
  --plan config/experiments/s006_a00_a10.yaml \
  --all-batches
```

The default destination is `build/s006-dry-run/`. The command refuses an existing
attempt directory so evidence is never overwritten. Each completed command prints
`motor_output=structurally-disabled`.

Run one batch by replacing `--all-batches` with, for example:

```sh
--batch s006-detached-batch
```

The restrained synthetic run supplies a dry calibration reference internally. A
future physical runner must not do that: it must bind a real, newly measured
post-attachment calibration instance.

## Preflight contract

The software-only preflight is:

```sh
PYTHONPATH=python pixi run python -m pidpendulum.s006_acquisition preflight \
  --plan config/experiments/s006_a00_a10.yaml \
  --batch s006-detached-batch
```

It reports the semantic plan hash, recipe hash, profile presence, and authority
state. In WS04 it always reports `hardware_authorized: false` and
`powered_ready: false`, even when profile files exist. A later powered runner must
add an explicit authorization boundary; preflight success alone cannot energize.

## Future attended batch sequence

This is the sequence WS05 must preserve after its powered implementation and a
separate authorization are reviewed:

1. The operator confirms the named batch, restraint/clearance, fuse, accessible
   cutoff, battery state, and required profile identities.
2. The Blue-local tool emits the ready indication and five-second countdown below.
3. The operator gives one final start confirmation. There are no prompts between
   phases.
4. Each phase holds zero output for at least ten seconds. Absolute arm rate must
   remain at or below `0.05 rad/s` for the final two seconds.
5. The local scheduler selects only an eligible predeclared block using measured
   battery voltage. It never waits for discharge or substitutes across strata.
6. At every phase boundary, the tool safely disarms, closes and hashes evidence,
   revokes the lease, exits the process, and creates fresh runtime identities.
7. The operator remains present until final safe-output confirmation and then uses
   the separately approved disconnect procedure.

This sequence is descriptive. WS04 contains no powered entry point.

## Beeps, countdown, and abort behavior

The frozen operator indication is five audible events:

1. `ready` immediately before the countdown;
2. `three` at three seconds remaining;
3. `two` at two seconds remaining;
4. `one` at one second remaining; and
5. `start` immediately before the batch would begin.

The terminal must also show the countdown and the exact batch identity. A missing
audio device is not permission to start silently; a future powered runner must fail
preflight or require an explicitly reviewed equivalent local indicator.

After start, any fault, invalid sensor, missing/out-of-range measured voltage,
deadline miss, lease expiry, logging failure, transition timeout, phase-separation
failure, operator abort, or 45-minute batch deadline commands safe output and
prevents every later phase. Automatic restart is forbidden.

## Phase separation and calibration

The detached batch uses the arm calibration instance. After the pendulum is attached,
the restrained batch requires a new calibration-instance identity and hanging-angle
reference. The count must be within 20 counts of its declared reference for this
recipe. Missing, stale, or out-of-tolerance references block the restrained phase;
they are never silently replaced by the pre-removal offset.

Each later phase identifies the immediately preceding manifest, process, lease, and
raw log. Validation recomputes the predecessor manifest hash, requires the same batch
attempt and consecutive index, checks safe termination, and rejects reused process,
lease, state, log, or manifest identity.

## Failure, interruption, and retry

The Blue-local orchestrator—not the Mac—owns progress and lease renewal. Losing SSH
or closing VS Code after final confirmation must not interrupt a healthy local
batch. Losing or stalling the local orchestrator stops lease renewal; the runtime
must reach safe output within its existing lease contract.

Completed phases remain immutable and are never rerun. A retry receives a new batch
attempt identity and links replacement evidence to the earlier attempt. Membership
uses only terminal status, never trajectory outcomes. Failed phases precede aborted
then not-started phases; declared group seeds break ties reproducibly.

Partial or failed evidence is retained. Do not edit a raw log, reopen a closed file,
or select a favorable attempt after inspecting motion.

## Evidence validation

Validate a generated batch by passing its directory:

```sh
PYTHONPATH=python pixi run python -m pidpendulum.s006_acquisition validate-bundle \
  --plan config/experiments/s006_a00_a10.yaml \
  --batch build/s006-dry-run/s006-detached-batch-attempt-01
```

Validation recomputes every evidence hash; checks required measured, applied,
derived, clock, and identity fields; requires contiguous 200 Hz release time and
sample error no greater than 0.5 ms; verifies zero output; and validates the complete
manifest chain. A mutation never causes the validator to rewrite evidence.

Repository verification is:

```sh
pixi run python -m pytest -q \
  tests/data/test_s006_contracts.py \
  tests/runtime/test_s006_acquisition.py
pixi run check
```

## Known limitations

- WS04 does not invoke the native Blue runtime, measure Blue scheduling latency, or
  test a physical motor-power path.
- Synthetic voltage traces exercise scheduler logic but are not physical evidence.
- Dry identities are explicit placeholders and cannot be reused by a powered run.
- Profile existence in preflight is not semantic A00 completion; WS03 and later
  integration must supply validated profile IDs and hashes.
- A future powered implementation requires review, explicit batch authorization,
  and the existing runtime safety envelope. Nothing here promotes a controller or
  parameter model.
