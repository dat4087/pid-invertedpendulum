# S001.WS06 — Final integration review

Decision: `CorrectionRequired`

## Reviewer independence and authority

- Reviewer: independent agent assigned only to `S001.WS06`
- Relationship to implementer: did not author WS01–WS05
- Review-only authority: inspect the exact commit, create disposable offline review
  workspaces, replay tests, perform adverse mutations in those workspaces, and write
  this review record
- Actions not authorized: implementation repair, dependency-network access,
  hardware, external archive mutation, commit, push, publication, or promotion

## Exact candidate boundary

- Sprint/workstream: integrated `S001.WS01` through `S001.WS05`
- Commit: `f803c0f417534059c747607e3030d909a2933511`
- Commit tree-entry manifest SHA-256 (`git ls-tree -r --full-tree`):
  `c0312c10b219e68da4713a59d2c43d895b8db481b6e60b41bb918c7b3726bb2a`
- Exact `git archive` SHA-256:
  `71d6452c0f53d87a0f41cd6ee9166896dcb83de19279cc1a5dfdc64891b1446f`
- Commit binary-diff SHA-256 relative to its parent:
  `fe27c6d3d462b788016db4ce8c5be920bcaf8a8cc64c2aa3ceadb0779d65f70a`
- WS05 artifacts:
  - smoke configuration:
    `2b5b433cd02dac9f824656d42b3008ef4953102f6dfce194f0283fb24cb63eed`
  - smoke implementation:
    `51fb0dddd51c498135d11b22ccf267508d40803635a92b8703ab2ce89c1c671b`
  - smoke tests:
    `c795edca95b6cd45836f83cf1669b995ae6ec608bcd4ab24148388e411eacc9c`
  - interoperability documentation:
    `3d97b7a2e9c8212a5f1d91efdff619389c42da163356e867b815e911f748a811`
  - Pixi manifest:
    `610c060cd82231ae07c6e51a6b488239c20df594d0b66efc72d4bcb4a1d6622a`
  - Pixi lock:
    `53cbffc02ba46505e7ed3e3dc87341fc070fcff15edad66b20d844c2947d3e58`

The committed WS04 identities match its accepted second-successor review exactly:

| Frozen artifact | SHA-256 |
| --- | --- |
| Source inventory | `f06b12158358d9d3ad8269695153eb2ea6272b3508b2b172d519a4c12f0a2b15` |
| Archive index | `e4f89eaf95ba274ee665a3b0656e7992601cc3b609994aa467a11f0b82ec6341` |
| Existing-results manifest | `355752e246b7b665b83f781cb836c56a4a4ec37b9924ac61f142313ac6de845e` |
| Dataset schema | `97543a65974890710b7d15d93b444c11ff1fa34013fd3b9db16bda578d01bcc1` |
| Run schema | `614059913b79bc5cdb196ce45546ce353a2de99f5ed4dadbe39d9abf1f6f186b` |
| DVC pointer | `e0a44801e76c97f1ea35c6e3b7a866e1a46dac465589170b2d0699d9f1037105` |
| Rollout contract | `e622bceb3c0d1397bb8151c1d48d987fe8eb45621902a130c7ab410bac29c4bf` |
| Scalar fixture | `5b7cc47a72fbb0828cd740339d5b289dfe3b1584c336fd755866203984dbfa3d` |
| Reference implementation | `3a3313e095a2e5993541f6516f2c4b1372197ed1b3bffa5ebb7b23a2faba8da8` |
| Fixture generator | `af5e643284b7aac31881486cc0ce7ee80475952c160831e113c0ec50dea928fd` |

The physical inventory remains 1,250 enumerated files and 401 retained sources,
with complete-enumeration identity
`274d5a0b4e50ea1ced3403e453ddab3685c38b04ca4badc582f4b38ced62b1d2`
and retained-list identity
`ef01398b78bf77b4438ee19c378bbecc7ba5fbbba68084aef841da4b681edee0`.
Every retained source remains `unassigned` and `inspected`; no holdout is claimed.

## Claims and gates reviewed

- Preservation of the independently frozen WS04 contracts, schemas, fixture,
  inventory, archive pointer, and reference implementation
- Exact-commit reproduction without Git metadata, ignored results, physical raw
  data, DVC cache, local DVC configuration, or personal configuration
- Scenario-to-scalar-rollout-to-validated-run-record interoperability
- Exact reference and terminal-decision comparison
- Two-run deterministic projection and observational-field separation
- Failure behavior before publication of a favorable run record
- Claim bounds and the physical-input disposition inherited from WS04

## Checks replayed

The exact commit was exported into a new temporary directory with `git archive`.
`pixi install --frozen --offline` completed using the existing package cache; no
dependency network was used.

| Check | Result |
| --- | --- |
| `pixi run model-learning-smoke --output build/review-first` | Pass |
| Second smoke execution to a distinct output directory | Pass |
| Independent deterministic projection of both run records | Pass: exact equality; elapsed observations differed |
| `pixi run python -m pytest -q tests/rollout/test_smoke.py` | Pass: 9 |
| WS01 focused tests | Pass: 10 |
| WS02 focused tests | Pass: 8 |
| WS03 fixture and mutation tests | Pass: 10 |
| `pixi run check` in the fresh archive | Pass: 334 Python, 17 native, and 50 runtime-integration tests; 7 skipped |
| Documentation coverage | Pass |

The archive contains tracked `.dvc/config` only with `analytics = false` and a
tracked ignore file. It contains no `.git`, `results/`, `.dvc/cache`,
`.dvc/config.local`, physical raw payload, prior build output, or personal remote
configuration. The smoke succeeded before and independently of the full test suite.
Because a Git archive has no repository metadata, its run records truthfully use
null repository-commit and dirty-diff observations; their configuration, manifest,
dependency-lock, and rollout-output hashes remain deterministic.

## Reviewer-selected adverse testing

| Required attack | Method and result |
| --- | --- |
| Frozen substitution after WS04 | Changed only the frozen fixture tolerances in the disposable archive. The smoke still returned success. Failed. |
| Omitted output validation | Replayed the maintained injected run-schema rejection. No favorable run record was written. Pass. |
| Reference mismatch hidden by changed tolerance | Set all fixture tolerances to `1.0` and changed an expected state by `0.5` in a nonselected fixture scenario. Fixture replay and the smoke both accepted it and wrote a successful record. Failed. |
| Reliance on ignored results, DVC state, or personal configuration | Exact archive with none of those inputs installed offline, ran twice, and passed the full suite. Pass. |
| Deterministic/observational misclassification | Removed `outputs` from the deterministic declaration, then separately added `execution.started_at`; `deterministic_projection()` rejected both mutations. Pass. |

The maintained tests also reject an alternate simulator, a missing manifest or
scenario, changed source hashes, invalid units and numerics, simulator failure,
terminal-decision mismatch, and output-schema failure before success publication.

## Findings

| Severity | Finding and evidence | Required correction |
| --- | --- | --- |
| Blocking | The smoke configuration names the frozen fixture but carries no expected fixture or tolerance identity, and the smoke record does not report one. `verify_fixture_document()` trusts tolerance values inside that same mutable fixture. Consequently, a loosened-tolerance fixture passes; a wrong expected value in a nonselected scenario also passes under the loosened tolerance, while the selected scenario still compares exactly and produces a favorable record. Thus the smoke does not prove that it consumed the WS04-frozen reference even though the exact reviewed commit happens to contain the correct bytes. | Bind every WS04 input consumed by the smoke—at minimum the fixture including tolerances, inventory, dataset schema, and run schema—to expected hashes in an authoritative committed configuration. Verify those hashes before semantic execution, include the identities in deterministic run evidence, and add maintained negative tests for a substituted fixture and a reference mismatch paired with loosened tolerances. Re-run the clean-archive and deterministic-projection gates, then obtain a successor WS06 review. |

## Evidence and claim audit

- Supporting evidence retained: exact commit/archive identities, preserved WS04
  hashes, offline clean-archive execution, two-run equality, focused/full suites,
  output-validation failures, and dependency-isolation inspection
- Contradicting/negative evidence retained: both successful frozen-substitution
  attacks and the missing fixture identity in deterministic run evidence
- Holdout custody valid: yes; no holdout exists and all physical sources remain
  inspected and unassigned
- Limitations and nonclaims visible: yes; interoperability disclaims physical
  accuracy, dataset suitability, accelerated-backend conformance, and controller
  readiness
- Promotion state distinct from work/experiment state: yes; no dataset, model,
  backend, planner, controller, or hardware runtime is promoted

## Physical-input disposition and readiness

The WS04 `ReproduciblePhysicalInputs` evidence remains valid for its exact 401-source
boundary: the pointer, directory object, archive index, retained hash, and source
identities are unchanged. Physical bytes are intentionally unnecessary for the
hardware-free smoke. S002 therefore has reproducible physical inputs available on a
properly configured authorized Mac, but S002 is not authorized by this review and
scientific suitability remains unevaluated.

S001 may not complete because the final integration gate does not bind its consumed
fixture and tolerances to the frozen identities. The implementation is otherwise
clean-archive reproducible and deterministic.

## Decision

`CorrectionRequired`. The exact commit preserves the WS04 artifacts and passes all
ordinary clean-archive checks, but its smoke success can be produced after a frozen
fixture/tolerance substitution. A corrected candidate requires a successor WS06
review. This decision authorizes no implementation repair, hardware action,
external archive mutation, S002 work, scientific claim, promotion, commit, push, or
publication.

---

# Successor review — frozen-input identity binding

Successor decision: `Pass`

This section records the mandatory review of the correction requested above. The
original `CorrectionRequired` review is retained unchanged as history. The reviewer
did not author or repair WS01–WS05 and changed only this review record.

## Successor candidate boundary

- Commit: `b63415f5a56e0a3c99ac4a875564c6b96a8fd949`
- Commit tree-entry manifest SHA-256 (`git ls-tree -r --full-tree`):
  `a476086a5c5252e0d071e44fe9042fb3034feb54323169c2dfa0d106f76082ff`
- Exact `git archive` SHA-256:
  `5f9f2acd41c91cb6ff239c1eaa27581afcd40bed0639284355abf62c05c722eb`
- Commit binary-diff SHA-256 relative to its parent:
  `6c32126c6ada5e61811f74f8ce6bbe8434947d3e52ba13e2434bf3aa913b75c6`
- Corrected integration artifacts:
  - authoritative smoke configuration:
    `b5d6f2a67d42885a35814904479845c37844a47d83110ba249eafc1b4bbb6728`
  - smoke implementation:
    `3fbf71517b670a04dc68b33f324f52672f7beefbd5a60d4fbba1ebc253cbf5ea`
  - smoke tests:
    `b6d5a082cd1a03f593a55ebbc2f0fcc2b57a87725e0df11d05c8dd0d652c278d`
  - experiment schema:
    `c3ccd22f6762feec8a44d43c71464b0d893f37f1b1b4e5336d29b58a0d683ab5`
  - Pixi manifest:
    `610c060cd82231ae07c6e51a6b488239c20df594d0b66efc72d4bcb4a1d6622a`
  - Pixi lock:
    `53cbffc02ba46505e7ed3e3dc87341fc070fcff15edad66b20d844c2947d3e58`

All accepted WS04 identities remain byte-for-byte unchanged:

| Frozen artifact | SHA-256 |
| --- | --- |
| Source inventory | `f06b12158358d9d3ad8269695153eb2ea6272b3508b2b172d519a4c12f0a2b15` |
| Archive index | `e4f89eaf95ba274ee665a3b0656e7992601cc3b609994aa467a11f0b82ec6341` |
| Existing-results manifest | `355752e246b7b665b83f781cb836c56a4a4ec37b9924ac61f142313ac6de845e` |
| Dataset schema | `97543a65974890710b7d15d93b444c11ff1fa34013fd3b9db16bda578d01bcc1` |
| Run schema | `614059913b79bc5cdb196ce45546ce353a2de99f5ed4dadbe39d9abf1f6f186b` |
| DVC pointer | `e0a44801e76c97f1ea35c6e3b7a866e1a46dac465589170b2d0699d9f1037105` |
| Rollout contract | `e622bceb3c0d1397bb8151c1d48d987fe8eb45621902a130c7ab410bac29c4bf` |
| Scalar fixture | `5b7cc47a72fbb0828cd740339d5b289dfe3b1584c336fd755866203984dbfa3d` |
| Reference implementation | `3a3313e095a2e5993541f6516f2c4b1372197ed1b3bffa5ebb7b23a2faba8da8` |
| Fixture generator | `af5e643284b7aac31881486cc0ce7ee80475952c160831e113c0ec50dea928fd` |

The 1,250-file enumeration, 401-source retained boundary, complete-enumeration hash
`274d5a0b4e50ea1ced3403e453ddab3685c38b04ca4badc582f4b38ced62b1d2`,
and retained-list hash
`ef01398b78bf77b4438ee19c378bbecc7ba5fbbba68084aef841da4b681edee0`
are also unchanged.

## Correction verification

The authoritative smoke configuration now pins seven consumed WS04 inputs: the
physical-data manifest and inventory, both schemas, rollout contract, scalar
reference implementation, and complete fixture containing its tolerances. The
smoke requires exactly that path set and verifies every byte hash before loading
the manifest, replaying the fixture, or running the simulator.

The successful run record includes the sorted seven-path identity mapping in the
`frozen-input-identities` acceptance result. `acceptance_results` is in the fixed
deterministic projection, so two executions must report identical identities.

The exact commit was exported into a new directory with `git archive`.
`pixi install --frozen --offline` completed from the existing package cache without
dependency-network access.

| Check | Result |
| --- | --- |
| First clean-archive smoke execution | Pass |
| Second execution to a distinct output directory | Pass |
| Independent deterministic projection | Pass: exact equality; host elapsed observations differed |
| Frozen identities in deterministic run evidence | Pass: all seven paths and hashes exactly equal the authoritative configuration |
| Maintained smoke tests | Pass: 11 |
| WS01 focused tests | Pass: 10 |
| WS02 focused tests | Pass: 8 |
| WS03 fixture and mutation tests | Pass: 10 |
| `pixi run check` in fresh archive | Pass: 336 Python, 17 native, and 50 runtime-integration tests; 7 skipped |

The fresh archive again contained no Git metadata, ignored `results/`, physical raw
payload, DVC cache, personal DVC configuration, or previous build outputs. Raw
physical bytes and personal configuration were not required by the smoke.

## Replayed adverse tests

| Attack | Result |
| --- | --- |
| Tolerance-only fixture substitution from the original review | Rejected with `frozen input hash differs` before output creation. |
| Wrong expected state in a nonselected scenario plus all relevant tolerances loosened to `1.0` | Rejected with `frozen input hash differs` before output creation. |
| Each of all seven pinned files changed independently | All seven rejected at the hash gate. Semantic validators, fixture replay, and simulator were replaced with tripwires and none was reached. |
| Output-schema validation omitted/fails | Maintained injected failure remains rejected without a favorable run record. |
| Ignored results, DVC cache, or personal configuration absent | Clean archive executes twice and passes the full suite. |
| Deterministic/observational field swap | Existing strict deterministic declaration and overlap validation remain passing in the full suite. |

The maintained tests now explicitly cover a substituted fixture, a wrong expected
state paired with loosened tolerances, and reporting of all frozen identities in
deterministic evidence. No new blocking, major, or advisory finding was identified.

## Evidence, physical inputs, and decision

Supporting and negative evidence are both retained: exact candidate identities,
two clean-archive runs, complete test results, seven independent pre-semantic
substitutions, and both formerly successful attacks. There is no holdout; all 401
physical sources remain `unassigned` and `inspected`. The WS04
`ReproduciblePhysicalInputs` disposition remains valid for that exact source
boundary, while scientific suitability, calibration validity, representativeness,
and physical-model accuracy remain unclaimed.

`Pass`. S001 satisfies its declared completion gates at the exact commit and hashes
above. S002 has reproducible physical inputs available on a properly configured,
authorized Mac, but this review does not authorize S002, inspect data suitability,
or promote a dataset, model, backend, planner, controller, or hardware runtime. It
also authorizes no hardware action, external archive mutation, commit, push,
publication, or other side effect.
