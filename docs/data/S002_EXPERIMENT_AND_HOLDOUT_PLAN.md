# S002 experiment and untouched-holdout plan

Status: candidate WS05 plan; hardware execution is not authorized by this document.

## Purpose

S002 found valuable physical telemetry but no claim tuple that meets every frozen
gate. This plan closes the gaps deliberately: first establish authoritative
calibration and parameter identities, then collect fit/development evidence, freeze
the candidate, and only then collect or release separately custodied validation and
holdout evidence.

The machine-readable authority is
[`config/experiments/s002_data_gap_matrix.yaml`](../../config/experiments/s002_data_gap_matrix.yaml).
It binds the exact protocol, corrected WS03 audit, and WS04 summary hashes. Every
observed failure code maps to at least one acquisition with signals, identities,
operating envelope, repetitions, stopping rules, safety prerequisites, duration,
and output paths.

## Ranked acquisition sequence

| Priority | ID | Purpose | Independent performance groups | Estimated time |
| ---: | --- | --- | ---: | ---: |
| 1 | `S002-A00` | Freeze sensor calibration and complete physical-parameter identities | 0 | 90 min |
| 2 | `S002-A10` | Detached/restrained motor-arm fit and development | 6 | 75 min |
| 3 | `S002-A11` | Motor-arm validation and sealed holdout | 4 | 50 min |
| 4 | `S002-A20` | Attached swing-up/capture/balance fit and development | 6 | 120 min |
| 5 | `S002-A21` | Attached validation and sealed holdout | 4 | 80 min |

The estimated total attended work is 415 minutes before setup overhead or failed
group replacement. Stopping rules prevent collecting all phases blindly: a failed
calibration blocks powered campaigns; fit/development failures block confirmation;
validation failures return the candidate to development without opening holdouts.

### Calibration and physical parameters

`S002-A00` creates two immutable, hashed identities rather than retroactively
attaching today's values to old logs. The calibration profile covers encoder scale
and direction, ADC angle mapping, dead zone, repeatability, and exclusions. The
physical profile covers every field named by the frozen protocol, including method,
units, provenance, uncertainty, and hardware identity. Initial geometry and motor
measurements establish version 1; `S002-A10` may derive a fitted version 2 from fit
groups. Version 2 freezes before validation or holdout acquisition.

### Motor and arm campaign

Each of six fit/development groups contains independently initialized detached and
restrained phases, randomized bidirectional duty blocks, COAST/BRAKE decays, and
three measured voltage strata. The campaign stops only after at least five fit and
one development groups pass identity, timing, missingness, action, direction, and
voltage gates. Hundreds of files from one continuous acquisition never substitute
for an independent group.

Two subsequent validation groups use the frozen profile and recipe. Two additional
groups go directly to holdout custody. Validation failure supersedes the candidate;
it does not trigger threshold changes or inspection of holdout trajectories.

### Attached dynamic campaign

Six fit/development groups deliberately cover swing-up, capture, and balance rather
than relying on occasional regime visits. Each group targets both horizons, both
swing-up action directions, multiple duty bins, positive/negative capture entry
rates, and sustained/perturbed upright intervals across three voltage strata.
Aborts, misses, faults, and invalid intervals remain evidence.

Only after fit/development coverage and preprocessing freeze do two validation and
two holdout groups execute the confirmation recipe. This ordering prevents the
present pattern—many motor samples but almost no qualifying capture/balance data—from
recurring.

## Common logging and quality contract

Every powered group records raw encoder/ADC, measured battery voltage, requested and
applied action/bridge, validity, faults, estimated four-state values, monotonic
release/sample clocks, and complete anonymous identities at 200 Hz. Manifests bind
the repository commit, binary hash, experiment configuration, calibration profile,
physical-parameter profile, and hardware unit.

No interpolation repairs physical evidence. Each claimed group must remain at or
below 1% missing/invalid required slots and at or below 0.5 ms nearest-rank p99
sample timing error. Variable-voltage claims require at least 90% complete measured
sequences and three occupied 0.5 V bins. Output bundles use
`results/s002-acquisition/{group_id}/` and later enter DVC under separately granted
archive authority.

## Future split and untouched-holdout custody

Twenty future performance groups are allocated before outcomes:

| Role | Groups | Fraction | Permitted use |
| --- | ---: | ---: | --- |
| Fit | 10 | 50% | Parameter/model fitting |
| Development | 2 | 10% | Feature, architecture, loss, and threshold choices |
| Validation | 4 | 20% | Frozen-candidate selection/evaluation |
| Holdout | 4 | 20% | One final predeclared claim after release |

The complete related acquisition group is indivisible. The project-owner role is
custodian. Before release, holdout access is limited to hashes, schema/manifests,
and safety-fault quarantine without performance interpretation. Plotting,
trajectories, metrics, fitting, normalization, and design decisions are forbidden.

Release requires frozen physics/calibration profiles, model architecture/features,
normalization, parameters/checkpoint, metrics, and numeric thresholds plus an
independent release record. If outcomes are consulted early, the entire group
becomes development data, affected claims are withdrawn, and a same-campaign
replacement is preallocated and acquired before inspection.

The 401 existing sources remain inspected and can never enter this holdout.

## Safety and authorization boundary

This plan does not energize hardware. Each powered group requires explicit attended
authorization. Existing mechanism clearance, fuse, cutoff, sensor preflight,
supervisor faults, output limits, lease/watchdog behavior, and zero-output shutdown
remain in force. The plan changes neither controller nor runtime safety behavior.

## Stopping and S003 handoff

S002's disposition is `DataInsufficient`. S003 remains blocked for physical
residual-model claims until calibration/parameter identities, fit/development
coverage, and validation gates pass while holdouts remain sealed. Software-only
pipeline work using synthetic fixtures and clearly exploratory analysis of existing
inspected data may continue, but cannot be represented as physical qualification.

Reproduce the evidence chain with:

```sh
pixi run s002-qualification
pixi run python -m pytest -q tests/data/test_s002_integration.py
```
