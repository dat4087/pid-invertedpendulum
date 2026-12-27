# S001 contract interoperability smoke test

The S001 smoke test proves that the frozen dataset, rollout, fixture, and run-record
contracts connect through one hardware-free command. It does not read `results/`,
pull DVC data, contact the Blue, train a model, or claim physical accuracy.

Run from the repository root:

```sh
pixi run model-learning-smoke
```

The command validates the inventoried dataset manifest without opening raw sources,
selects the committed `positive-drive` scenario from the frozen scalar fixture,
executes the maintained simulator, requires an exact result and terminal-decision
match, validates the run record, and writes:

- `build/s001-model-learning-smoke/rollout.json`
- `build/s001-model-learning-smoke/run-record.yaml`

The record explicitly separates deterministic evidence from host observations.
Repeated executions must match in the declared deterministic projection; timestamps,
elapsed time, architecture, operating system, and runtime version are observational.

For clean-clone acceptance, archive the exact authorized candidate commit into a new
temporary directory, install its locked Pixi environment, and run the command there.
The Git archive intentionally excludes ignored physical data, DVC cache/configuration,
build products, and personal settings. Dependency installation or network access
requires its own authorization; an already populated package cache may be used.

Contract validity and deterministic parity establish interoperability only. They do
not establish dataset suitability, calibration validity, physical-model accuracy,
accelerated-backend conformance, or controller readiness.

## Candidate acceptance evidence

Candidate commit `da86f6d` was exported with `git archive` into a new directory with
no Git metadata or ignored files. `pixi install --frozen --offline` succeeded from
the existing package cache. In that extracted tree, `pixi run
model-learning-smoke`, all 9 smoke tests, and `pixi run check` passed: 334 Python
tests, 17 native tests, and 50 runtime-integration tests passed; 7 tests were
skipped. This acceptance did not read `results/`, use DVC state, contact hardware,
or access the network.

After final-review correction, commit `b63415f` repeated the same clean offline
procedure. It passed 11 smoke tests and the full suite (336 Python, 17 native, and
50 runtime-integration tests; 7 skipped). Two smoke runs had identical deterministic
projections and reported the seven pinned WS04 input identities. Independent adverse
testing changed each pinned input and confirmed all seven substitutions were rejected
before semantic validation or simulation.

