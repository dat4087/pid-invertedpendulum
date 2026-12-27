# S001.WS06 — Conformance, benchmark, and integration

Status: `Planned`

## Agent prompt

Integrate the dataset/run contract, scalar reference, residual contract and
baseline, CPU runner, PyTorch, and Mojo/MAX prototypes without changing their frozen
semantics. Run one predeclared
benchmark matrix only on conforming backend classes. Produce a reproducible report
covering accuracy, decision agreement, compile/warm-up, transfers, latency,
throughput, memory, and determinism for simulation and learning-relevant workloads.
Report dependency cost as installed size and
direct dependency count. Report maintainability as source lines, backend-specific
test lines, required toolchains, and known unsupported paths. Do not select
a backend based only on peak speed or conceal unsupported/failed paths.

## Inputs, ownership, and deliverables

Depends on WS01–WS05 and WS08–WS10 and owns
`config/benchmarks/rollout_backends.yaml`,
`python/pidpendulum/rollout/benchmark.py`, its Pixi task,
`tests/rollout/test_backend_benchmark.py`, and the generated S001 comparison report.
It may propose a backend recommendation. It does not own individual backend
semantics, dataset split changes, physical model claims, or deployment.

Before timing, freeze three workloads: one rollout; batches of 100, 1,000, and
10,000 scenarios with explicitly seeded parameter variation; and candidate scoring
of 32 actions for each of 1,000 initial states. If host memory cannot run a size,
record it as unsupported without silently substituting another size. Validate
outputs during measurement. Separate compile, warm-up, transfer, compute,
synchronization, and end-to-end time. Record device, precision,
workers, macOS Low Power Mode, power-source state, versions, and p50/p95/p99 timings
from at least 30 measured repetitions after at least 5 warm-up repetitions.

Also freeze residual workloads from WS09/WS10: preparation of 10,000 examples; one
forward and backward training step for batches of 32, 256, and 1,024 where training
is supported; residual-only inference; and combined physics-plus-residual prediction
for batches of 1, 100, 1,000, and 10,000. Use the identical baseline architecture,
weights, examples, precision class, and validation rules across supported stacks.
An unsupported training capability is a reported result, not permission to substitute
a different learning problem.

## Acceptance and handoff

One documented command must reproduce the comparison from declared manifests and
emit run records. Every included performance result must name a passed conformance
class; rejected paths remain visible.

Run from the repository root:

```sh
pixi run benchmark-rollout-backends
pixi run python -m pytest -q tests/rollout/test_backend_benchmark.py
pixi run check
```

Submit a promotion record for any recommended backend, but do not self-promote it.
Handoff
to WS07 includes exact candidate/diff identity, reports, raw compact metrics,
contradictions, complexity assessment, and proposed decisions.

Nonclaims: the benchmark does not validate physics, train a neural model, or choose
the Blue runtime.
