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

---

## Successor review of corrected candidate `67b61e9`

Decision: `CorrectionRequired`

### Independence, authority, and candidate identity

- Reviewer: a fresh independent agent assigned to `S006.WS02`; the reviewer did
  not author WS01 or the corrections.
- Exact commit reviewed:
  `67b61e97beb70d2334e1edea61029547a2fab134`.
- Candidate worktree before the review: clean.
- Frozen semantic plan identity reported and reproduced by the maintained
  validator:
  `d6df0dec6110c4771be48cb7a3c09e7ae810888186d93f634c171af656592dc3`.
- Review authority was limited to inspection, disposable adverse cases, test
  replay, and this review record. No candidate repair, hardware access, result
  collection, DVC/archive mutation, installation, fitting, training, commit,
  push, publication, or promotion was performed.

The prior `847b08b` review above remains the historical disposition for that exact
candidate. This section is a separate successor review and does not rewrite the
earlier failure.

### Corrected-candidate artifact identities

| Artifact | SHA-256 |
| --- | --- |
| `config/experiments/s006_a00_a10.yaml` | `7fa13e7b67e3bc3123ed1ba17a41f325af900dccd625970e9a2faace92eada68` |
| `config/schemas/s006_acquisition_manifest.schema.json` | `5e9e107ba60e95a20060264815464052ffdd89265c478490f65cbe360e7f16b9` |
| `config/schemas/s006_acquisition_plan.schema.json` | `dd2b2fb974f5e050934c4e572bdf77aa93048f79ce3a14083bf7e480d4da40f0` |
| `config/schemas/s006_calibration_profile.schema.json` | `5df28167bbecf5c7e5ca7d34af14c2dde8c2b6a2f6184414585f9614edc77b89` |
| `config/schemas/s006_physical_parameter_profile.schema.json` | `c9c8e65ab0c8c730b2a814945252bc9e0a42cc19a0926bcf1948aac2c4b2ed3f` |
| `docs/data/S006_ACQUISITION_CONTRACT.md` | `23939a6a5a0472fbfd1c7bb65f008d5eeb826710bea6d144ecf1a7571ffda51d` |
| `python/pidpendulum/s006_contracts.py` | `45ec626ebc6a54ffc2e4d62376e6d486a69b7a77db8ac66bfc28c17c607e201b` |
| `tests/data/test_s006_contracts.py` | `f641378eaa6b0d057fdbf2417a3bc888962c850346b15ec30be010ecac08a227` |
| `tests/fixtures/s006/golden_contract_v1.yaml` | `db0852f565c435d963f2dc7181ae513d326494aa663c906238fa6520aa76e948` |

### Verification replayed

| Check | Result |
| --- | --- |
| `pixi run python -m pytest -q config/tests tests/data` | Pass: 207 tests |
| `pixi run check-docs` | Pass |
| `pixi run check` | Pass: 423 Python tests, 7 skipped; 17 native tests; 50 runtime-integration tests |

The whole-plan semantic identity now rejects every consequential substitution
demonstrated by the original review, including threshold, fit/development,
measured/derived, phase-transition, and scheduler-threshold mutations. Bound input
hashes, canonical profile self-hashes, the exact 28 effective parameters, frozen
fit sectors/scaling/bootstrap rules, A00 method descriptions, deterministic block
construction, and the golden schedule prefix also replayed successfully.

### Disposable adverse evidence

The reviewer constructed in-memory documents from the maintained fixtures and
called the maintained semantic validators. The following invalid documents were
accepted without exception:

| Attack | Incorrect document accepted |
| --- | --- |
| Calibration value/type/unit substitution | A `complete` profile used the string `banana` and units `kelvin` for encoder counts per revolution. |
| Physical value/type/unit substitution | A `complete` direct profile used the string `banana` and units `seconds` for gravity. |
| Fit/development provenance leakage | An effective candidate can name the development group, an arbitrary group, or omit the intended exact fit-group set because `source_group_ids` is not checked by `validate_physical_profile`. |
| Profile hardware-identity mismatch | A field-level anonymous hardware ID can differ from the profile hardware ID and still pass. |
| Scheduler-log substitution | `scheduler_decision_log.path` and its hash can identify a different file than the `scheduler-decisions` entry in `files`. |
| Separation-evidence substitution | A noninitial `complete` phase can leave all predecessor identities and the predecessor-log hash null while setting the verification booleans true. |
| Evidence-role duplication | A complete manifest can contain duplicate evidence roles because only the set of roles is compared. |

These attacks are more than schema-shape concerns: accepted profile values cannot
be consumed numerically, role leakage violates the frozen split boundary, and an
unlinked manifest cannot prove the process/log/lease separation on which independent
group initialization depends.

### Findings and required corrections

| Severity | Finding | Required correction |
| --- | --- | --- |
| Blocking | Profile completeness validates only non-null values, nonempty arbitrary unit/method/provenance strings, and broad status classes. It does not validate each required field's data type, dimensional unit, permitted derivation method, or agreement between field and profile hardware identity. Consequently semantically unusable `complete` profiles pass. | Define a field contract for every A00 calibration and direct-physical output: exact value shape/type, units, allowed method/provenance class, uncertainty representation, and hardware-identity consistency. Enforce it in the maintained validator and add wrong-type, wrong-unit, wrong-method, and cross-hardware adverse tests. |
| Blocking | `validate_physical_profile` does not require an effective candidate's `source_group_ids` to equal the five preassigned fit groups. The schema also does not require `source_group_ids` or `fit_protocol_id` at document level. This permits fit/development leakage or unverifiable fit provenance. | For `effective-acceleration-v2` candidates, require exactly the five frozen fit group IDs, reject development/validation/holdout/arbitrary IDs, and require the fit-protocol identity. For direct v1, mechanically constrain the appropriate empty/nonfit lineage. Add adverse tests. |
| Blocking | A manifest does not bind `plan_sha256` to the frozen semantic plan identity, bind the scheduler-log summary to the corresponding file entry, require exactly one of each evidence role, or prove predecessor process/lease/log linkage for later phases. Verification booleans can be asserted with null predecessor evidence. | Bind plan identity to the canonical frozen hash; require unique exact evidence roles; require scheduler path/hash equality across both representations; encode phase position or predecessor requirements; and mechanically verify cross-phase process, lease, manifest, log, state-reset, and safe-output separation in a batch ledger or batch-level validator. Add first-phase and later-phase golden/adverse cases. |
| Blocking | The A00 contract does not carry forward S002-A00's required seeded randomization of direction and reference-angle order with a recorded seed. Fixed list order appears instead, and no A00 seed/order-generation rule or golden case is present. | Add a precommitted A00 seed, exact order-generation algorithm, recorded-order evidence, and a golden case covering direction/reference order. Preserve the repeated-measurement requirements and do not derive the order after outcomes are visible. |
| Major | The fitting metric contract does not state unambiguously which population supplies candidate-adequacy metrics. If only the development group is used, requiring 25 windows in every Cartesian scope/direction/bridge/voltage/horizon cell can be infeasible: three required voltage bins need at least 75 short-horizon windows per scope/direction/bridge, while one development phase provides at most 54 before exclusions. If fit and development are pooled, the development group is no longer an independent acceptance check. The named bias threshold omits bridge and horizon while the declared cells include both. | State separately which fit data produce fit diagnostics and which development data produce acceptance metrics. Define required versus observed cells, aggregation from the full cell dimensions to the named bias metric, and a recipe-feasibility proof for every required cell under the chosen population. Missing-voltage coverage must produce the declared acquisition disposition rather than an internally impossible candidate rule. Add a golden metric table including missing cells and threshold boundaries. |
| Major | The golden schedule fixture verifies only the first twelve selections for one group, one batch, and one voltage stratum. It does not exercise phase counterbalancing, group versus batch seed roles, hysteretic stratum transitions, retries, or the recorded eligible-set/score/priority decision replay required by WS02. | Add compact golden traces that cover both phase orders, a voltage-boundary transition, full decision records, changed completed quotas, and retry membership/order. Assert the final sequence or a full-sequence digest so later selections cannot drift unnoticed. |

### Preserved improvements and bounded conclusion

The corrected candidate materially improves the foundation. Exact-plan hashing now
closes schema-valid plan substitution; bound source identities are verified;
profile self-hashing is constructible; unavailable required fields no longer count
as complete; the fitted parameter vocabulary and most numerical fit choices are
explicit; and the manifest names the required evidence classes and record fields.
These changes resolve substantial portions of every original finding.

They do not yet make every downstream-required profile, provenance boundary,
manifest separation claim, A00 order, scheduler replay, and adequacy decision
mechanical. Passing maintained tests therefore demonstrates internal consistency,
not readiness for independently implemented A00/A10 execution.

### Successor disposition

`CorrectionRequired`. WS03 and WS04 remain blocked pending correction and another
independent review of an exact successor candidate. This disposition freezes
nothing and authorizes no hardware. Physical collection, fitting, training,
archive/DVC mutation, dataset/model/controller promotion, commit, push,
publication, and later S006 work remain unauthorized by this review.

---

## Third review of successor candidate `b5d9941`

Decision: `CorrectionRequired`

### Independence, authority, and candidate identity

- Reviewer: a fresh independent agent assigned to `S006.WS02`; the reviewer did
  not author WS01 or either correction.
- Exact commit reviewed:
  `b5d9941adb426cbab3a51efd89e4f193b6576d1e`.
- Candidate worktree before review: clean.
- Reproduced semantic plan identity:
  `55f0b39153ede190f3cf4fa62fd502cf6dbe42526b50dfdce5bf25ee339371de`.
- Authority remained limited to inspection, disposable adverse cases, test replay,
  and this review record. No candidate repair, hardware access, result collection,
  archive/DVC mutation, installation, fitting, training, commit, push, publication,
  or promotion occurred.

The two earlier `CorrectionRequired` reviews above remain the dispositions of their
exact candidates. This section records a distinct successor review and does not
rewrite that history.

### Candidate artifact identities

| Artifact | SHA-256 |
| --- | --- |
| `config/experiments/s006_a00_a10.yaml` | `624a496c7699af43243eb9d5a1990d37e05c1aafa4241355f19b1b9fcf2e4e15` |
| `config/schemas/s006_acquisition_manifest.schema.json` | `05597dd6a9290f1175ff5d54e4b6c277d8d94204d58112221b08a56c4710e607` |
| `config/schemas/s006_acquisition_plan.schema.json` | `dd2b2fb974f5e050934c4e572bdf77aa93048f79ce3a14083bf7e480d4da40f0` |
| `config/schemas/s006_calibration_profile.schema.json` | `5df28167bbecf5c7e5ca7d34af14c2dde8c2b6a2f6184414585f9614edc77b89` |
| `config/schemas/s006_physical_parameter_profile.schema.json` | `ba3b8eb79b27b3186a6047de5bda6bf2c5ca6dce3e8eaf1ff6e5000ffe10ba03` |
| `docs/data/S006_ACQUISITION_CONTRACT.md` | `c54813d30497f6dbd15370b99ec0df8283de993ad9af343866e8b0d00a8d1db9` |
| `python/pidpendulum/s006_contracts.py` | `cf3e7da941093a803ae2ac5c33d8a28635b553d872828fd2ef2fe0c26d0b39cf` |
| `tests/data/test_s006_contracts.py` | `f971ae282251eb219d370b75c0d3bea81ed4ed54d99e588ed213d8b8d99d6ee8` |
| `tests/fixtures/s006/golden_contract_v1.yaml` | `ef575df1d5e6e69046cfa7df3dbf29c8ef777e2a2cc9f3f832296343ce078c49` |

### Verification replayed

| Check | Result |
| --- | --- |
| `pixi run python -m pytest -q config/tests tests/data` | Pass: 211 tests |
| `pixi run check-docs` | Pass |
| `pixi run check` | Pass: 427 Python tests, 7 skipped; 17 native tests; 50 runtime-integration tests |

The candidate now rejects wrong numeric types, dimensions, cross-hardware field
assembly, effective-profile group leakage, manifest plan substitution, duplicate
evidence roles, and scheduler path/hash substitution. It also implements canonical
A00 ordering, voltage hysteresis, scheduler-decision construction, full schedule
digests, and explicit fit-versus-development populations. These are material
improvements over `67b61e9`.

### Disposable adverse evidence

The reviewer constructed in-memory profiles and manifests from maintained test
fixtures and called the maintained semantic validators. Both of these consequential
invalid documents were accepted:

- a complete physical profile changed gravity's method to
  `s006-a00-completely-invented`; the prefix-only method check accepted it despite
  the contract's claim that invented methods are rejected; and
- a later-phase complete manifest supplied arbitrary non-null predecessor manifest,
  process, lease, and log identities; no prior manifest or batch ledger was needed
  to establish that those values belonged to the immediately preceding phase.

Static inspection also found an active metric contradiction: the adequacy metrics
still require `required_cells_with_minimum_25_windows_fraction`, while the metric
contract and explanatory document require eight windows. Both values are protected
by the same semantic plan hash, so an implementer cannot determine which gate is
authoritative.

### Findings and required corrections

| Severity | Finding | Required correction |
| --- | --- | --- |
| Blocking | The metric contract simultaneously names a 25-window adequacy fraction and an eight-window required-development-cell minimum. The golden case exercises only the latter. This makes candidate acceptance internally contradictory. | Replace the two meanings with one consistently named numeric gate, update prose and feasibility reasoning, and add golden boundary cases for one below, at, and above the sole threshold. |
| Blocking | A00 and retry randomization remain incomplete. A00 orders each unique direction/pair only once although three repeated passes are required, and neither calibration schema nor another evidence contract carries the declared seed/generated/completed order. Group seeds are never consumed by the scheduler, their distinct role from batch seeds is undefined, and retry “seed priority” has no derivation or ordering implementation. The retry fixture tests membership only. | Define complete repeated A00 trial identities and order, add schema/validator-bound order evidence, define every seed's sole purpose and derivation, and implement/golden-test retry ordering (including replacement and not-started phases) without trajectory access. Remove unused seeds rather than leaving implied behavior. |
| Blocking | Later-phase separation is established from self-asserted non-null strings. `validate_manifest` does not accept or validate the immediately preceding manifest/batch ledger, enforce same batch attempt and previous phase index, or bind predecessor manifest/process/lease/log identities to that evidence. An arbitrary predecessor passes. | Add a batch-ledger or paired-manifest validator that verifies an unbroken phase-index chain, same attempt/batch, previous-manifest content hash, previous process/lease/log equality, current process/lease inequality, safe termination, and state reset. Add first, valid-later, skipped, substituted, cross-attempt, and cross-batch golden/adverse cases. |
| Major | Method and provenance validation uses permissive prefixes. Any invented `s006-a00-*` method and any unrelated path below `config/` or `results/s002-acquisition/` pass. Status class is likewise not defined per field. This does not implement the promised per-field permitted method/provenance contract. | Enumerate the allowed method identity and status/provenance class for every calibration/direct/effective field, or bind them to an exact versioned source-method table. Add wrong-but-prefixed method and unrelated-but-prefixed provenance attacks. |
| Major | Golden scheduler coverage is still narrower than claimed. Full-sequence digests cover three fixed-stratum phase schedules, but the fixture does not contain full decision records, completed-quota state, hysteresis transitions in both directions, initial/out-of-range/no-input behavior, phase counterbalance, or retry order. Maintained tests check only two selections and three upward/stay transitions. | Add compact golden input/output traces for all transition boundaries and aborts, both phase orders, changed quotas, full decision fields, and retry order; verify fixture values rather than only hard-coded test literals. |

### Bounded conclusion and disposition

The third candidate closes most profile shape, role leakage, scheduler identity,
and metric-population gaps. Exact-plan hashing continues to reject consequential
plan substitutions, source identities remain bound, and authority/claim boundaries
remain appropriately narrow. However, acceptance criteria, randomization evidence,
retry behavior, predecessor custody, and allowed profile methods are still not
mechanical enough for independent A00/A10 implementations to agree without policy
invention.

`CorrectionRequired`. WS03 and WS04 remain blocked pending a corrected exact
candidate and another independent review. This review freezes nothing and
authorizes no hardware. Physical collection, fitting, training, archive/DVC
mutation, dataset/model/controller promotion, commit, push, publication, and later
S006 work remain unauthorized.

---

## Final bounded review of successor candidate `507beb3`

Decision: `Pass`

### Independence, authority, and candidate identity

- Reviewer: a fresh independent agent assigned to `S006.WS02`; the reviewer did
  not author WS01 or any correction candidate.
- Exact commit reviewed:
  `507beb3367ff70a7e6adb1de2f3cab13ee89605c`.
- Candidate worktree before review: clean.
- Reproduced semantic plan identity:
  `f313a1b63c77e0fdf8958f3d160a2efccfc0825c767ca99bb94af6a6b9f28361`.
- Review authority was limited to inspection, disposable adverse cases, check
  replay, and this review record. No candidate repair, hardware access, result
  collection, DVC/archive mutation, installation, fitting, training, commit,
  push, publication, or promotion occurred.

The three earlier `CorrectionRequired` sections remain the historical decisions
for their exact candidates. This section reviews only `507beb3` under the bounded
acceptance criteria adopted before that candidate was created.

### Candidate artifact identities

| Artifact | SHA-256 |
| --- | --- |
| `config/experiments/s006_a00_a10.yaml` | `a6d4fbe52c36f61f9dd13aab5754d39ad445afafb957d87a4886b8d57197871b` |
| `config/schemas/s006_acquisition_manifest.schema.json` | `05597dd6a9290f1175ff5d54e4b6c277d8d94204d58112221b08a56c4710e607` |
| `config/schemas/s006_acquisition_plan.schema.json` | `dd2b2fb974f5e050934c4e572bdf77aa93048f79ce3a14083bf7e480d4da40f0` |
| `config/schemas/s006_calibration_profile.schema.json` | `9da9916a2d21d32f035d5057bda1c6b4c695dee032fc6666bb32f57ac2e9e647` |
| `config/schemas/s006_physical_parameter_profile.schema.json` | `ba3b8eb79b27b3186a6047de5bda6bf2c5ca6dce3e8eaf1ff6e5000ffe10ba03` |
| `docs/data/S006_ACQUISITION_CONTRACT.md` | `82600eb1a45ca612009cd858084624057eab36427985d472b8afe0da9620e83d` |
| `python/pidpendulum/s006_contracts.py` | `b869f5a1351c523b07fac8db19bab48c902f4ce03db432919ba183001434c870` |
| `tests/data/test_s006_contracts.py` | `23263940d16af236a0f59bd75b421a6a51bf7320d3f2d956602e3ff3f871825a` |
| `tests/fixtures/s006/golden_contract_v1.yaml` | `478674d3c026db56df7e04c50618c56dbefd89cc4de3071f488232f54565a287` |

### Verification replayed

| Check | Result |
| --- | --- |
| `pixi run python -m pytest -q config/tests tests/data` | Pass: 212 tests |
| `pixi run check-docs` | Pass |
| `pixi run check` | Pass: 428 Python tests, 7 skipped; 17 native tests; 50 runtime-integration tests |

### Resolution of the bounded findings

- **Metric gates:** the contradictory 25-window adequacy key is gone. Candidate
  acceptance has one eight-window minimum per required observed development cell
  and requires a `1.0` fraction of those cells to meet it. The separate sprint-level
  25-window criterion remains an aggregate sign/duty campaign-coverage gate, not a
  second per-cell acceptance threshold. Golden cases cover seven, eight, and nine
  windows plus an absent-voltage `CoveragePending` disposition.
- **A00 order evidence:** the deterministic order contains all six repeated encoder
  trials and all 24 repeated ADC direction/angle trials. Trial identities include
  factors and one-based repetition. The calibration schema retains seed, generated
  order, and completed order; semantic validation rejects a changed seed or order.
- **Seed and retry meaning:** the A00 seed controls only A00 ordering, batch seeds
  control normal block tie-breaking, and group seeds control only retry tie-breaking.
  Retry membership excludes completed phases, ranks failed/aborted/not-started,
  hashes the new attempt identity with the group seed and identity, and never reads
  trajectory outcomes. The golden retry case reproduces the complete expected order.
- **Manifest custody:** individual manifests retain exact evidence roles, plan and
  scheduler identities, phase position, and separation assertions. The batch-chain
  validator additionally requires consecutive indices, one batch and attempt,
  the preceding manifest's canonical hash, exact preceding process/lease/raw-log
  identities, distinct current process/lease identities, and safe predecessor
  termination. Adverse cases reject arbitrary hashes, skipped phases, and
  cross-attempt substitution.
- **Profile semantics:** every required calibration/direct/effective field now has
  a numeric shape, dimensional unit, exact status, exact versioned method identity,
  bounded evidence-root class, uncertainty, and matching anonymous hardware ID.
  Adverse cases reject invalid types and units, cross-hardware assembly, invented
  methods including valid-looking `s006-a00-*` prefixes, unrelated acquisition
  paths, and fit/development lineage leakage.
- **Representative deterministic evidence:** maintained fixtures and focused tests
  cover A00 order digests, normal scheduling and changed quotas, both batch seeds,
  a hysteresis boundary, retry ordering, fit arithmetic, metric boundaries, and a
  valid/adverse manifest chain. The bounded criterion does not require duplicating
  every already-enforced unit-test branch inside one YAML fixture.
- **Authority and claims:** the plan remains planning-only with hardware authority
  false. S002 inputs and runtime/safety sources are hash-bound. Fit and development
  roles remain disjoint. Passing produces at most an A11 candidate and makes no
  validation, pendulum-dynamics, controller-promotion, or independent physical-
  parameter-identification claim.

### Bounded observations for implementation

WS03/WS04 should call the maintained semantic validators rather than treating JSON
Schema alone as sufficient, and bundle validation should call
`validate_manifest_chain` on each retained phase prefix/final chain. Implementers
may add ordinary boundary tests while building those consumers. Such duplication
is not a foundation-freeze blocker unless it exposes a concrete divergent result,
custody break, or safety failure.

### Disposition and frozen scope

`Pass`. Candidate `507beb3` makes the downstream-required scientific meaning,
custody boundaries, seed use, retry order, fitting rules, acceptance gates, paths,
and claim limits mechanical enough for independent WS03/WS04 implementations.
This pass freezes those S006 foundation contracts and unblocks WS03/WS04
implementation.

This pass authorizes **no hardware execution**. It also grants no authority for
physical collection, DVC/archive mutation, installation, fitting, training,
commit, push, publication, or dataset/model/controller promotion. Those actions
remain subject to their workstream prerequisites, policies, and explicit user
authority.

---

## WS03/WS04 command-amendment review of candidate `1595ef9`

Decision: `CorrectionRequired`

### Boundary and verification

An independent reviewer inspected exact commit
`1595ef9b04bfd2bb106d9be807b024fd268a21eb`. The scientific thresholds, split
roles, safety limits, fitting rules, custody vocabulary, and claim boundaries are
unchanged from the bounded `507beb3` pass. The command-only amendment correctly:

- adds `PYTHONPATH=python` to repository module commands that otherwise fail from
  a clean shell;
- rebinds the semantic plan, maintained validator, golden fixture, and dry-run
  recipe to
  `72d5b102b56436221af496f53f13b0de405edcc829781b0bde9700783830a9f7`;
- keeps the plan frozen, planning-only, and without hardware authority; and
- exposes only output-disabled preflight, dry-run, and bundle-validation commands.

The amended plan command, A00 plan command, and A10 preflight ran successfully.
Preflight reported missing profiles, `hardware_authorized: false`, and
`powered_ready: false`. The structural backend imports no motor adapter and rejects
every nonzero-duty/non-standby request.

| Check | Result |
| --- | --- |
| `pixi run python -m pytest -q config/tests tests/data/test_s006_contracts.py tests/data/test_s006_calibration.py tests/runtime/test_s006_acquisition.py` | Pass: 161 tests |
| `pixi run check` | Pass: 449 Python tests, 7 skipped; 17 native tests; 62 runtime-integration tests |
| Formatting, lint, and documentation coverage | Pass |

### Blocking findings

1. **WS03 cannot yet execute its authorized future procedure mechanically.** The
   implementation plans encoder/ADC trials, derives their scale/sign, checks exact
   dual entry, and emits blocked profiles. It does not define or ingest the complete
   immutable A00 observation bundle, construct complete calibration/direct-physical
   profiles, or deterministically derive the required geometry/inertia, free-decay,
   arm-drag, and motor-electrical fields. Repository commit/tool identities,
   timestamps, raw manifest, exclusions, failures, and derivation lineage therefore
   still require ad hoc manual construction. Physical authorization would not fix
   that tooling gap. The statement that software-only tooling is complete is too
   broad; WS03 should remain `InProgress` or explicitly blocked on implementation
   as well as later physical authority.

2. **WS04 retry custody is incomplete despite `Completed` status.** A dry batch may
   choose attempt number 02 and the shared function can order retry membership, but
   every phase manifest still writes `predecessor_attempt_id: null` and
   `retry_reason: null`. No API consumes a prior partial attempt, verifies completed
   phases are excluded, or binds replacement evidence to that attempt. Thus the
   required linked replacement attempt is not implemented.

3. **Unexpected failures discard already completed partial evidence.** On any
   exception, `run_dry_batch` recursively removes its temporary batch directory.
   This can erase closed phases produced before a later logging/transition failure,
   contrary to the workstream requirement that failed and partial logs remain
   distinguishable and retained. The explicit `abort_after_phase` test publishes a
   partial bundle, but does not protect the ordinary exception path.

### Disposition

`CorrectionRequired`. The narrow command/hash amendment itself passes and does not
reopen the frozen scientific foundation. However, WS03/WS04 handoff statuses claim
more implementation completeness than the candidate provides. Correct the A00
bundle/profile construction path and A10 retry/partial-evidence custody, add adverse
tests, then replay a successor integration review before WS04 is marked completed
or WS03 requests a physical session.

This review authorizes no hardware, collection, archive/DVC mutation, installation,
commit, push, fitting, training, publication, or promotion. Profile absence
continues to block WS05.

---

## WS03/WS04 custody-correction review of candidate `58cb3be`

Decision: `CorrectionRequired`

### Boundary and verification

An independent reviewer inspected exact commit
`58cb3bed5abb6a26cd0a4e00f25ad92b02306b4b`. The reviewer did not author the
candidate and made no candidate repair. The command/hash amendment remains correct,
the plan remains frozen without hardware authority, and the dry-run backend still
has no powered adapter and rejects nonzero output.

| Check | Result |
| --- | --- |
| `pixi run python -m pytest -q config/tests tests/data/test_s006_contracts.py tests/data/test_s006_calibration.py tests/runtime/test_s006_acquisition.py` | Pass: 167 tests |
| `pixi run check` | Pass: 455 Python tests, 7 skipped; 17 native tests; 64 runtime-integration tests |
| Formatting, lint, and documentation coverage | Pass |

### Resolution of the three predecessor findings

The candidate closes the three findings recorded for `1595ef9`:

1. WS03 now consumes exact dual-entered observation documents, enforces every
   frozen encoder/ADC trial position and complete physical-field vocabulary,
   derives deterministic profiles, retains both original byte streams with hashes,
   refuses overwrite, and rejects mismatched, missing, or malformed dead-zone
   evidence.
2. WS04 attempt 02 and later require the preceding bundle and a retry reason, bind
   its index hash and attempt identity, exclude completed groups, reproduce the
   frozen retry order, populate manifest lineage, and reject missing or cross-batch
   predecessors.
3. An unexpected failure after closed phases publishes a partial bundle with
   terminal statuses and failure metadata; a failure before any phase leaves no
   false bundle. The retained prefix remains hash- and custody-valid.

### Blocking custody finding

The new A00 finalizer does not validate the identities that make the retained raw
bundle attributable and private. Disposable mutations showed that all of the
following complete candidates are accepted and produce `complete` profiles:

- `repository_commit: banana` instead of a 40-character Git identity;
- `tool_sha256: banana` instead of a SHA-256 identity;
- `captured_at_utc: banana` instead of a timestamp; and
- `bundle_id` values `../other`, `user@example.com`, and the empty string.

The bundle ID is embedded in tracked profile provenance, so the accepted values can
create path traversal-like lineage, empty lineage, or PII-bearing provenance. This
is a concrete dataset-custody and repository-privacy failure, not a request for
exhaustive validation. The Dataset Custody policy requires acquisition repository,
software/tool, source, and privacy identities to be mechanical.

Require an anonymous path-safe bundle ID, a lowercase 40-hex repository commit, a
lowercase 64-hex tool hash, and a parseable UTC timestamp with an explicit accepted
format before profile construction or file publication. Add adverse tests for the
mutations above. The finalized manifest should continue to carry these validated
values unchanged.

### Disposition

`CorrectionRequired`. Retry and partial-evidence custody are now sufficient, and
the complete-profile construction path is substantively present. One small but
blocking input-identity validation correction remains before the A00 finalizer can
be treated as ready for separately authorized physical observations.

This disposition authorizes no hardware, collection, archive/DVC mutation,
installation, fitting, training, push, publication, or promotion. WS03 and WS05
remain blocked.

---

## WS03 metadata-custody successor review of candidate `e0a5204`

Decision: `Pass`

### Boundary and verification

An independent reviewer inspected exact commit
`e0a52047700caeff80610eebd09682825e4d5fd9`. The reviewer did not author or
repair the candidate. The change is limited to A00 bundle-metadata validation and
its adverse tests; no scientific threshold, split, safety limit, controller,
profile vocabulary, or hardware authority changed.

The validator now rejects non-anonymous or path-shaped bundle, hardware, and
calibration-instance identities before constructing provenance. It requires a
lowercase 40-hex repository commit, lowercase 64-hex tool identity, and a parseable
UTC timestamp ending in `Z`. Disposable attacks confirmed rejection of the prior
examples (`../other`, `user@example.com`, empty bundle ID, `banana` commit/hash/
timestamp) plus a non-UTC offset timestamp. Validated metadata continues unchanged
into the retained manifest and profile provenance.

| Check | Result |
| --- | --- |
| `pixi run python -m pytest -q config/tests tests/data/test_s006_contracts.py tests/data/test_s006_calibration.py tests/runtime/test_s006_acquisition.py` | Pass: 175 tests |
| `pixi run check` | Pass: 463 Python tests, 7 skipped; 17 native tests; 64 runtime-integration tests |
| Formatting, lint, documentation coverage, and `git diff --check` | Pass |

### Preserved predecessor corrections

The complete dual-entry A00 finalizer, immutable bundle/profile generation, linked
retry custody, completed-phase exclusion, and retained mid-batch failure evidence
remain covered by the focused suite. WS04 remains structurally output-disabled and
imports no powered adapter. Missing physical A00 evidence still blocks complete
profiles and WS05; this review does not convert synthetic evidence into a physical
claim.

### Disposition

`Pass`. The final concrete metadata-custody blocker from `58cb3be` is closed, and
the WS03 software handoff plus completed WS04 output-disabled tooling are suitable
for their declared bounded uses.

This pass authorizes no hardware, physical collection, archive/DVC mutation,
installation, fitting, training, push, publication, or dataset/model/controller
promotion. WS03 remains blocked on separately authorized A00 measurements, and
WS05 remains blocked on complete validated profile identities plus its own explicit
hardware authority.
