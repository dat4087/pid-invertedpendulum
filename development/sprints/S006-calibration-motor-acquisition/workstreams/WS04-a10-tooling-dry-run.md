# S006.WS04 — A10 tooling and output-disabled dry run

Status: `Completed`

## Agent prompt

Implement the frozen A10 recipe generator, bundle writer, preflight, and quality
checks. Exercise both complete six-phase compound batches with motor output disabled.
Demonstrate that required signals, identities, clocks, hashes, role assignment,
counterbalanced scheduling, automatic transitions, abort handling, and zero-output
shutdown are captured. Do not energize hardware or inspect future physical outcomes.

## Objective

Make the powered campaign routine, reproducible, and mechanically reject malformed
evidence before attended acquisition begins.

## Prerequisites and authoritative inputs

- Depends on WS02 `Pass`; WS03 profiles are inputs to physical execution, not needed
  to implement schema-complete dry-run fixtures.
- Frozen WS01 contracts, S002-A10 definition, runtime safety interfaces, and Pixi
  environment.

## Ownership

- May modify exactly: `python/pidpendulum/s006_acquisition.py`,
  `tests/runtime/test_s006_acquisition.py`,
  `config/experiments/s006_a10_recipe.yaml`, and
  `docs/hardware/S006_A10_OPERATOR_RUNBOOK.md`.
- May read but not change: controller algorithms, S002 evidence, raw results, A00
  outputs, and safety limits.
- Shared Pixi/status/report files belong to WS06.

## Deliverables

- deterministic seeded block generator covering both directions, four duty bins,
  detached/restrained scopes, drive/coast/brake, and three voltage strata;
- deterministic voltage-stratum scheduler and counterbalanced phase orders;
- preflight and output-disabled two-batch dry-run command;
- atomic immutable bundle writer and retry/predecessor linkage;
- validators for identity, timing, missingness, action/voltage coverage, raw hashes,
  and split roles; operator runbook with exact beeps/countdown and abort behavior.

## Implementation constraints

Output-disabled tests must make motor energization structurally impossible, not
depend on operator restraint. Never fabricate battery voltage or measured samples.
The generator records its seed and full order before execution. A retry gets a new
group/attempt identity. Failure and partial logs are retained. Code and tests require
purpose, units/timing, failure behavior, and non-obvious rationale comments.

Mechanical configuration uses the WS01-frozen blocked schedule to minimize
reattachments and is not randomized across individual actions. The generator still
randomizes the frozen action factors within each block. It must require and record a
calibration-instance reference check after every reattachment before allowing an
attached/restrained block to become runnable.

After one final batch-start confirmation, no prompt or remote Mac connection is
needed between phases. The Blue-local supervisor renews the lease only while the
orchestrator and native loop make progress. Each transition performs the frozen
zero-output settling check, finalizes and hashes the phase log/manifest, revokes the
lease, verifies safe/disarmed output, exits the native process, and starts a fresh
process, lease generation, estimator/controller state, manifest, log, and identity.
Fault, invalid sensor/voltage, missed deadline, lease expiry, logging failure,
transition timeout, or the 45-minute deadline prevents all remaining phases and
commands safe output. Do not remove or rename the runtime acknowledgment that no
independent motor-power watchdog is present.

## Required tests and verification

```sh
pixi run python -m pytest -q tests/data/test_s006_contracts.py tests/runtime/test_s006_acquisition.py
pixi run check
```

## Acceptance criteria

- Identical seed/contracts produce identical block plans and IDs; different seeds
  alter order without altering required coverage.
- Dry run produces six valid group manifests/log structures within each of two
  output-disabled compound batches, with all required identities represented.
- Missing voltage, invalid clocks, raw hash changes, role leakage, partial writes,
  missing/stale reattachment calibration, and aborts are detected in tests.
- Dry-run evidence covers the frozen 10-second/2-second/`0.05 rad/s` initialization,
  matching two-phase group assembly, interruption, and calibration-drift behavior.
- Synthetic falling, flat, noisy-bin-boundary, and out-of-range voltage traces prove
  deterministic settled-median/hysteresis scheduling, counterbalancing, quota
  accounting, no-eligible `coverage_pending`, no discharge-only waiting, and safe abort.
- Loss of Mac/SSH after start does not interrupt local execution; loss of the local
  orchestrator or its lease interrupts it safely.
- Fault injection rejects reused process IDs, lease generations, estimator state,
  open or continued logs, or manifests across phases and proves no later phase
  starts after a separation failure.
- Abort/retry tests preserve completed phases, create linked replacement attempts,
  retain the frozen remaining order/priorities, and never select attempts by outcome.
- Shutdown/abort tests show zero commanded output within the existing runtime
  contract; no physical output is energized.

## Non-goals and nonclaims

No hardware acquisition, parameter fitting, threshold changes, or performance
claim.

## Review requirement

Self-review before WS05; final independent review in WS07.

## Handoff

Provide exact dry-run/preflight/powered command templates, plan hash, test results,
known limitations, and confirmation that WS03 profile hashes are required at run
time.
