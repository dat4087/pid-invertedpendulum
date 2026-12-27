# S001.WS03 — Deterministic parallel CPU scenario runner

Status: `Planned`

## Agent prompt

Implement a deterministic CPU-parallel scenario runner against the frozen dataset
and rollout contracts. Preserve scenario IDs, derived seeds, ordering, failures,
and non-batched reference results regardless of worker count. Use a configurable
worker pool. The default worker count must be `max(1, logical_cpu_count - 2)` and must
never exceed the scenario count. Do not modify the scalar reference, dataset
splits, plant equations, or result criteria.

## Inputs, ownership, and deliverables

Depends on WS01 and WS02. Own
`python/pidpendulum/rollout/parallel_cpu.py`, its CLI/Pixi task,
`tests/rollout/test_parallel_cpu.py`, and its usage documentation. Deliver
serial/parallel equivalence, deterministic failure accounting, stable output
ordering, interruption behavior, and run-record emission.

Tests cover worker counts 1, 2, and the default; deliberately reordered completion;
one failed scenario; fixed seed identity; interruption; and the worker-count limit.
On interruption, stop accepting work, join or terminate workers, emit a run record
marked incomplete, and return a nonzero exit status. Benchmarking in
this workstream is diagnostic only; WS06 owns comparative claims.

## Acceptance and handoff

All reference cases and a fixed batch of at least 100 scenarios spanning every
fixture category defined by WS02 must match serial results within the frozen class
and preserve exact identities/order.

Run from the repository root:

```sh
pixi run python -m pytest -q tests/rollout/test_parallel_cpu.py
pixi run check
```

Self-review is sufficient unless shared contract changes are proposed. Handoff lists
API, commands, resource defaults, measured diagnostic throughput, limitations, and
outputs consumed by WS06.

Nonclaim: CPU parallelism does not qualify model accuracy or establish superiority
over GPU backends.
