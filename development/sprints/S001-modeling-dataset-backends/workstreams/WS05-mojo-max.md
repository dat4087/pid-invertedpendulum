# S001.WS05 — Mojo/MAX rollout and learning-capability prototype

Status: `Planned`

## Agent prompt

Build a Mojo/MAX prototype isolated under `prototypes/mojo_rollout/` for batched
rollout, scoring, dataset preparation, residual inference, and combined
physics-plus-residual prediction on the Mac. Evaluate automatic differentiation and
residual training if the installed/supported Modular stack exposes the needed
capabilities; otherwise record the precise unsupported boundary. Follow both frozen
contracts. First verify
platform/toolchain availability without
mutating the environment; request authority before installing Modular packages or
the Metal toolchain. Measure CPU and Apple-GPU paths only after conformance. Do not
rewrite the project around Mojo or make MAX a Blue dependency.

## Inputs, ownership, and deliverables

Depends on WS01, WS02, and WS09. Own `prototypes/mojo_rollout/`, its Pixi task,
`tests/rollout/test_mojo_adapter.py`, a dependency/install proposal, and usage
documentation. Deliver
capability detection, exact versions, tensor layouts, deterministic behavior,
reference comparisons, run records, a capability matrix for data preparation,
rollout, differentiation/training, inference, and combined prediction, and
unsupported-platform behavior that exits nonzero, names the missing tool or
platform, and emits no success record.

Tests cover reference vectors, batch order, invalid inputs, precision, critical
decisions, causal feature and residual-target parity, forced-zero residual
equivalence, combined prediction, and absence of an installed toolchain. Training
or automatic-differentiation tests are required only if marked supported in the
capability matrix. Generated build products remain ignored. Network access and
installation are separate user-authorized actions.

## Acceptance and handoff

The prototype either passes the conformance class frozen by WS02 or records a
reproducible rejection or blocker. Do not conceal skipped checks. Run from the
repository root using the final Pixi task created and documented
by this workstream:

```sh
pixi run test-mojo-rollout
pixi run check
```

If the toolchain is unavailable and installation is unauthorized, record the first
command as blocked, not passed. Independent backend-candidate review occurs in WS07
after WS06 comparison. Handoff includes setup requirements, commands, parity
evidence, the timing fields required by WS06, source/test line counts, required
toolchains, failures, and nonclaims.

Nonclaim: Mojo/MAX viability on the Mac does not qualify learned-model accuracy,
inference, or deployment on the Blue.
