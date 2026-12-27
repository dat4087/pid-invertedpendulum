# S001.WS04 — PyTorch/MPS rollout and learning infrastructure

Status: `Planned`

## Agent prompt

Implement one PyTorch backend for the frozen rollout and learned-residual contracts.
Support batched physics rollout, residual-model input preparation, differentiable
training operations, residual inference, and combined physics-plus-residual
prediction on CPU and Apple MPS where supported. Establish binary64 CPU conformance
and the WS02-defined MPS conformance class before benchmarking. Preserve objective
terms and decisions. Do not change reference fixtures or install/upgrade PyTorch
without explicit dependency authority.

## Inputs, ownership, and deliverables

Depends on WS01, WS02, and WS09. Own
`python/pidpendulum/rollout/pytorch_backend.py`,
`tests/rollout/test_pytorch_backend.py`, a dependency proposal if needed, and usage
documentation. Deliver capability detection, CPU/MPS selection, batch rollout,
dataset-tensor preparation, training/inference primitives, and combined prediction.
An explicit `cpu` request must use CPU. An explicit
`mps` request must either use MPS or exit nonzero and name the unavailable
capability; it must not silently use CPU. Deliver metadata, conformance results, and
run-record integration.

Tests cover shapes, scalar/batch parity, reference vectors, invalid numerics,
precision differences, unavailable MPS, critical decision agreement, causal feature
construction, residual target calculation, gradient availability, forced-zero
residual equivalence, and combined prediction. Device transfer and synchronization
must be explicit in later timings.

## Acceptance and handoff

WS02 must name the MPS precision class and numerical tolerances before this work
begins; WS04 may not loosen them after seeing results. The backend either passes
that class or is retained as a truthfully rejected prototype. Shared-contract
changes require coordinated review.

Run from the repository root:

```sh
pixi run python -m pytest -q tests/rollout/test_pytorch_backend.py
pixi run check
```

Handoff includes exact dependencies, supported devices and precision, commands,
parity evidence, failures, and the WS06 benchmark entry.

Nonclaim: PyTorch conformance or baseline utility does not select PyTorch for a
production training stack or Blue runtime.
