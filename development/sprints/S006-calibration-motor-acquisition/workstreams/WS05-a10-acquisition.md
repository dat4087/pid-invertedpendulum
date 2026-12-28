# S006.WS05 — A10 automated motor/arm acquisition

Status: `Planned`

## Agent prompt

Execute the frozen A10 plan as two interaction-free compound batches only after WS03
and WS04 pass. Before each batch, show its identity, six ordered phases, roles,
plant scope, plan/profile hashes, preflight result, voltage policy, and maximum
duration, then wait for one explicit authorization. After start, require no operator
or Mac interaction between phases. Preserve every attempt and report failures
without changing the recipe or criteria. The Blue-local orchestrator stops the
complete batch on any safety/runtime fault.

## Objective

Acquire five fit and one development motor/arm groups with complete measured input,
timing, identity, and lineage evidence.

## Prerequisites and authoritative inputs

- Depends on WS03 A10-ready handoff and WS04 passing dry run.
- Frozen group allocation, profile-v1 hashes, recipe/plan hash, runtime binary hash,
  repository commit, and operator runbook.
- Each powered batch has separate authorization; earlier authorization
  does not carry forward automatically.

## Ownership

- May write new immutable bundles only under
  `results/s002-acquisition/{preallocated-group-or-attempt-id}/` and an append-only
  ledger at `results/s002-acquisition/s006-execution-ledger.jsonl`.
- May not change code, recipes, profiles, thresholds, group roles, prior bundles, or
  tracked reports during execution.

## Deliverables

- six complete group bundles or retained partial/failed attempts;
- per-group manifest, raw telemetry, hashes, preflight, termination, deviations,
  retry linkage, and preliminary schema/quality result;
- end-of-acquisition handoff that lists evidence but performs no fitting.

## Implementation constraints

The operator controls battery connection and mechanism configuration and remains
able to use the cutoff, but need not respond during a running batch. Existing fuse,
cutoff, supervisor faults, duty limits, lease/watchdog, and zero-output shutdown stay
enabled. The local runner announces the reviewed audible countdown. Do not ask the
operator to defeat a fault or safety interlock. Do not replace a failed group in
place; allocate a linked new attempt through the frozen procedure.

Follow the frozen blocked configuration order so the pendulum is not repeatedly
removed merely to interleave actions. Record each detach/reattach event. After every
reattachment, complete the reviewed hanging-angle reference check and bind the new
calibration-instance ID before any attached/restrained acquisition; a failed or
missing check blocks that acquisition rather than reusing the earlier offset.

## Required tests and verification

Before each compound batch:

```sh
pixi run python -m pidpendulum.s006_acquisition preflight --plan config/experiments/s006_a00_a10.yaml --batch BATCH_ID
```

The powered command is printed by the validated preflight and must exactly match the
command frozen in `config/experiments/s006_a00_a10.yaml`. After each batch:

```sh
pixi run python -m pidpendulum.s006_acquisition validate-bundle --batch BATCH_ID
```

## Acceptance criteria

- Every batch energization has a contemporaneous explicit authorization and successful
  preflight record.
- Every phase attempt terminates at zero output and retains a hash-verified bundle,
  including aborts and failures.
- Every phase has a finalized log/manifest and distinct process, lease generation,
  and reset state; a failed separation check prevents the next phase.
- Both batches require no operator input after start, finish within 45 minutes, and
  stop before any later phase after a fault, invalid voltage, timeout, or lease loss.
- Five planned fit groups and one planned development group complete, or the
  workstream returns `Incomplete` with exact missing groups and no qualification
  claim.
- No outcome is labeled validation/holdout and no recipe/criterion changes during
  acquisition.

## Non-goals and nonclaims

No fitting, plots used for design, qualification, A11/A20/A21, or S003 work.

## Review requirement

Self-review of custody/ledger; WS06 analyzes, WS07 independently reviews.

## Handoff

Provide bundle IDs/hashes, roles, authorization/preflight/termination status,
failures/retries, and whether all six planned groups are available for WS06.
