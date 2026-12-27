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

