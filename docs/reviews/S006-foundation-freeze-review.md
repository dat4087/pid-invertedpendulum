# S006.WS02 — Independent foundation-freeze review

Decision: `CorrectionRequired`

## Reviewer independence and authority

- Reviewer: independent agent assigned to `S006.WS02`; did not author WS01.
- Review authority: inspect the exact committed WS01 candidate, replay validation,
  create disposable synthetic mutations, and write only this review.
- Actions not authorized: candidate repair, hardware access, result collection,
  archive or DVC mutation, fitting, training, commit, push, publication, or
  promotion.

No hardware was operated and no physical result data or holdout outcome was read.

## Exact candidate boundary

- Commit: `847b08be7717be58d3118ba35fa1f8abb7af65d8`
- Candidate worktree before this review: clean.
- Candidate artifact SHA-256 values:

| Artifact | SHA-256 |
| --- | --- |
| `config/experiments/s006_a00_a10.yaml` | `d40adf31116e5b1be5eae5b9545c90e1590758dd754c7f4f7ef3349e8191f59b` |
| `config/schemas/s006_acquisition_manifest.schema.json` | `b30a8e3aa06a9226f622af6a2d3644b28b19ca0f1d99d7c5e91a6e13ed821fee` |
| `config/schemas/s006_acquisition_plan.schema.json` | `da221d11442b4384c389ef44f862aa382aaa30bc1b2dd0c11be12db84a1efa04` |
| `config/schemas/s006_calibration_profile.schema.json` | `5df28167bbecf5c7e5ca7d34af14c2dde8c2b6a2f6184414585f9614edc77b89` |
| `config/schemas/s006_physical_parameter_profile.schema.json` | `c9c8e65ab0c8c730b2a814945252bc9e0a42cc19a0926bcf1948aac2c4b2ed3f` |
| `docs/data/S006_ACQUISITION_CONTRACT.md` | `897c0a4562c0e1d0ac76691ed5c3512730dabc93e518795fe35815038e37170b` |
| `tests/data/test_s006_contracts.py` | `b9e91d7a767224d11d8c6d218be5f51293523317a2c5b0a8d3a6e37a3b9f30ce` |

The S002 input identities and the hash-bound runtime and safety sources match the
candidate declarations exactly.

## Verification replayed

| Check | Result |
| --- | --- |
| `pixi run python -m pytest -q config/tests tests/data` | Pass: 199 |
| `pixi run check-docs` | Pass |
| `pixi run check` | Pass: 415 Python tests, 7 skipped; 17 native tests; 50 runtime-integration tests |

Passing maintained tests shows that the checked implementation is internally
consistent. It does not establish that the schemas freeze all consequential plan
semantics or that two independent implementations must produce the same schedule,
fit, and qualification result.

## Disposable adverse evidence

The reviewer mutated parsed synthetic metadata only. The following consequential
plan substitutions remained schema-valid:

| Attack | Incorrect candidate accepted |
| --- | --- |
| Candidate-threshold substitution | One-step RMSE threshold changed to `999999` |
| Fit/development leakage | A development group added to `fit_groups_only` |
| Measured/derived substitution | Battery voltage moved from measured to derived |
| Phase-transition weakening | `revoke_lease` changed to `false` |
| Scheduler-threshold substitution | A hysteresis threshold changed |

Two invalid profiles also remained schema-valid:

- a `complete` calibration profile containing an unavailable required
  measurement; and
- a `complete` physical-parameter profile missing required parameters.

The focused tests detect some exact-file mutations, but do not close these contract
paths. For example, fitting thresholds are tested only for positivity, the exact
14 parameter names are not frozen, and development-to-fit leakage is not directly
rejected.

## Findings and required corrections

| Severity | Finding | Required correction |
| --- | --- | --- |
| Blocking | The acquisition-plan schema largely requires property presence without freezing the consequential values in A00, batches, phase boundaries, action design, scheduling, retry rules, record fields, and fitting protocol. The accepted mutations above retain the same plan identity. | Constrain every adopted vocabulary, threshold, role, measured/derived classification, transition invariant, parameter identity, fitting choice, and decision rule, either in schema or in a versioned maintained validator. Add an adverse test for each frozen choice. |
| Blocking | A `complete` calibration or physical profile need not contain usable values for every required item. The test helper can distinguish gate completeness, but no maintained profile reader/validator makes that distinction part of the frozen interface. | Make `complete`/`candidate` status conditional on the exact required fields and allowed availability/provenance states, or provide and freeze a versioned validator used by all consumers. Exercise missing, unavailable, substituted, and extra required-item cases. |
| Blocking | The acquisition manifest cannot mechanically prove the required evidence. It uses `recipe_sha256` instead of the required `controller_or_recipe_config_sha256`; it lacks scheduler-decision-log identity/content, required telemetry/raw-log roles and record fields, and a batch-level cross-phase separation ledger. | Define those identities, evidence roles, required record fields, scheduler decisions, and process/lease/log/state separation evidence in the manifest contract and adverse tests. Use one unambiguous recipe/config field name consistent with S002 and the S006 record contract. |
| Blocking | Seeded balanced action generation is not reproducible from the plan. Block-ID construction, the balanced-permutation algorithm, and the distinct uses of group and batch seeds are undefined. The scheduler hashes a `block_id` that the contract never constructs. | Specify stable inputs, block construction, PRNG/hash algorithm, seed derivation, permutation and tie rules, and emit a small golden schedule fixture that independent implementations reproduce exactly. |
| Blocking | Fitting and evaluation rules permit materially different implementations: sign-to-gain/loss selection and direction-boundary behavior; Jacobian parameter scaling; bootstrap method and confidence level; numerical bound-contact definition; adequacy-cell dimensions/aggregation; and bias/RMSE window selection and weighting are unspecified. | Add equations, units, boundary ownership, scaling, estimators, confidence procedure, aggregation, weighting, and deterministic tie/missing-data rules, with golden synthetic examples. |
| Major | A00 requires `gravity_m_s2` without an explicit measurement/source method. Coordinate-sign calibration is only partly implied, while back-EMF/current-loss bounds and uncertainty rules remain qualitative. | Give every required A00 field a reproducible source or method, unit, uncertainty rule, availability state, and acceptance decision. Make qualitative bounds numeric or explicitly classify them as unavailable and constrain downstream claims. |
| Major | Both profile schemas require an internal `sha256` but never define what bytes it identifies. A hash of the complete file including itself is not constructible. | Define canonical serialization and exclusions, or state that the value hashes a named source bundle. Add a maintained calculation and mutation test. |

## Supported and frozen portions

The candidate already establishes useful foundations that should be preserved in a
correction:

- exact S002 and runtime/safety-source identities;
- hardware authority remains false;
- five fit-group identities and one development-group identity are preassigned;
- detached and restrained orders are counterbalanced;
- the two automated batches retain explicit phase process, lease, log, and state
  boundaries in the declarative plan;
- the safety contract is exact and hash-bound; and
- voltage-aware scheduling, no-discharge waiting, retry intent, and claim
  boundaries are clearly motivated and generally well documented.

Source comments, test explanations, and contract prose are generally thorough.
The blockers concern enforceability and remaining ambiguity rather than the overall
experimental direction.

## Disposition

`CorrectionRequired`. WS01 is a strong declarative candidate, but the acquisition,
profile, evidence, schedule-generation, and fitting interfaces are not yet complete
and mechanical enough for A00/A10 execution by independent agents without policy
invention or post-outcome discretion.

WS03 and WS04 remain blocked pending a corrected exact candidate and successor
independent WS02 review. Hardware work, physical collection, fitting, training,
later workstreams, dataset/model/controller promotion, commit, push, and
publication remain unauthorized by this review.
