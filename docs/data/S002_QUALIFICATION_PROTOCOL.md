# S002 physical-dataset qualification protocol

Status: frozen candidate for the successor S002.WS02 protocol-freeze review.

The machine-readable authority is
`config/datasets/s002_qualification_protocol.yaml`, validated by
`config/schemas/dataset_qualification.schema.json`. It fixes the evidence rules
before aggregate outcomes from the 401 physical sources are examined.

The protocol asks two separate prediction questions: whether physical evidence can
support all four state outputs after one 5 ms interval and after 20 intervals
(100 ms). It evaluates motor/arm characterization, swing-up, capture, and balance
separately. A passing sample count cannot replace the required independent related
acquisition groups.

Each example uses five causal state/validity samples in oldest-to-newest order,
including the initial boundary, with no padding across a source, group, reset, or
invalid interval. Targets are absolute continuous/unwrapped future states at the
declared endpoint. A window belongs to its initial-boundary regime; a later regime
crossing is retained as a label. Detached and restrained pendulum configurations
remain separate plant scopes.

Pure validators define downstream contracts before outcomes: windows must preserve
history/horizon lineage, existing related groups cannot leak across split roles,
measured-voltage coverage is recalculated from per-window provenance, and every
full/reduced/failed result carries all eight scope dimensions. The protocol's
canonical parsed SHA-256 is
`cd50f54f1b7d907e66ccf333783039a735f355771d7db6a62333c0067d057986`;
any content change requires a new reviewed revision.

Calibrated windows use absolute future SI states. When a source lacks calibration
identity, a separate reduced window contract can retain only raw encoder/ADC count
deltas from the initial boundary to the endpoint. The two target vocabularies and
calibration scopes are mutually exclusive; raw deltas cannot be presented as
calibrated state evidence.

Full claims require causally available inputs, applied motor action and bridge mode,
measured battery voltage, calibrated coordinates, timing/missingness limits,
direction and duty-bin coverage, at least five related groups, and independent
validation when at least six groups qualify. Missing voltage or calibration may
produce a named reduced scope, never an inferred full claim.

Existing sources remain inspected and may become fit, development, validation, or
excluded evidence only. Untouched holdout evidence must come from future acquisitions
allocated before their outcomes are inspected.

Validate the candidate from the repository root:

```sh
PYTHONPATH=python pixi run python -m pidpendulum.dataset_qualification.protocol
pixi run python -m pytest -q tests/data/test_qualification_protocol.py
```

These checks read committed metadata and hashes only. They do not retrieve or inspect
raw telemetry, calculate coverage, qualify a dataset, or authorize hardware work.

