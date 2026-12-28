# S002.WS01 — Qualification protocol and rubric

Status: `Completed`

## Agent prompt

Implement the machine-readable S002 protocol before inspecting aggregate physical
outcomes. Encode the sprint's signal, provenance, regime, horizon, timing,
missingness, grouping, action, voltage, calibration, split, and decision rules. Bind
the protocol to exact S001 input hashes. Do not calculate regime results.

## Prerequisites and ownership

- Depends on completed S001 and the exact inputs in the S002 README.
- May modify `config/datasets/s002_qualification_protocol.yaml`,
  `config/schemas/dataset_qualification.schema.json`,
  `python/pidpendulum/dataset_qualification/protocol.py`,
  `tests/data/test_qualification_protocol.py`, and
  `docs/data/S002_QUALIFICATION_PROTOCOL.md`.
- May read but not change S001 artifacts. Raw telemetry may be inspected only for
  schema/field-name reader probes, not aggregate outcomes.
- WS05 owns `pixi.toml`, sprint status, and the final summary.

## Deliverables and constraints

The schema requires every numeric threshold and edge listed in the sprint. The
protocol enumerates causal input/target provenance by regime; 5 ms and 100 ms
horizons; annotation precedence; group split rules; permitted reduced scopes; and
all failure codes. It contains exact S001 commit/artifact hashes, never `latest`.

## Required tests

```sh
pixi run python -m pytest -q tests/data/test_qualification_protocol.py
pixi run check
```

Tests reject missing thresholds, ambiguous bin edges, unknown units/provenance,
absent hashes, holdout assignment to existing data, horizon drift, and nonfinite
values. Two serializations must be byte-identical.

## Acceptance, non-goals, and handoff

Every required sprint decision maps to a schema-required field. Valid full, reduced,
and failed synthetic decisions pass; every named mutation fails. No physical
qualification outcome is calculated. Handoff includes hashes, commands, threshold
table, implementation questions, and confirmation that outcomes were not inspected.
WS02 performs independent review.

