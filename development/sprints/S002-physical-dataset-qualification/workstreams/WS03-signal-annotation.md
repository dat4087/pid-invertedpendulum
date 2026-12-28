# S002.WS03 — Signal audit, annotations, and derived windows

Status: `Completed`

## Agent prompt

Using only the WS02-frozen protocol, audit all 401 sources and 23 related groups.
Record signal presence/provenance, calibration, clocks, gaps, validity, resets, and
reader support. Deterministically annotate regimes and create traceable 5 ms/100 ms
window metadata without modifying raw samples or deciding qualification.

## Prerequisites and ownership

- Depends on a WS02 `Pass`; physical bytes use the reviewed DVC pointer when
  separately authorized.
- May modify `config/datasets/s002_annotated_windows.yaml`,
  `python/pidpendulum/dataset_qualification/audit.py`,
  `python/pidpendulum/dataset_qualification/annotate.py`,
  `tests/data/test_signal_audit.py`, `tests/data/test_window_annotation.py`, and
  `docs/data/S002_SIGNAL_AUDIT.md`.
- Raw sources are read-only. WS03 may not edit protocol or issue pass/fail decisions.

## Deliverables and constraints

Each source gets field/provenance/unit/clock/calibration/reader/gap status. Each
window identifies source ID/hash, group, record indices, monotonic time bounds,
regimes, state/action/voltage provenance, validity, exclusions, and derivation
revision. Annotation precedence resolves overlaps deterministically. Raw counts,
estimated SI states, and measured SI states remain distinct.

## Required tests

```sh
pixi run python -m pytest -q tests/data/test_signal_audit.py tests/data/test_window_annotation.py
pixi run check
```

Tests cover every source once; changed/missing bytes; malformed records; gaps,
resets, wrap/dead-zone invalidity; group leakage; provenance mislabeling; and
byte-identical regeneration.

## Acceptance and handoff

Exactly 401 dispositions and 23 groups match S001. Every window has lineage and
satisfies frozen rules; every rejection has a reason. Raw hashes remain unchanged.
No qualification or holdout claim appears. Handoff includes hashes, commands,
annotation/exclusion counts, and reader limitations for WS04 and WS06 review.

## Completion evidence

- Audited exactly 401 frozen source hashes across 23 related groups without changing
  raw bytes.
- Emitted the candidate `PhysicalDerived` audit and reversible compact lineage at
  `config/datasets/s002_annotated_windows.yaml`.
- Documented reader semantics, provenance, topology inference, calibration absence,
  exclusions, encoding, and WS04 limitations in `docs/data/S002_SIGNAL_AUDIT.md`.
- Protected hash failures, malformed input, boundary/validity/fault exclusions,
  deterministic annotations, exact encoding round trips, and complete artifact
  coverage with focused tests.
- Made no qualification, split, holdout, model, or controller decision.

### Revision 2 corrective replay

After WS04 exposed that revision 1 did not retain complete-window voltage provenance
or exact group missingness, WS03 was replayed from the same hash-verified raw bytes.
Revision 2 adds those derivations without changing the frozen protocol, window
selection, raw data, or custody state. Tests distinguish a valid initial voltage
from a valid complete sequence and verify exact scheduled/missing slot counts.

