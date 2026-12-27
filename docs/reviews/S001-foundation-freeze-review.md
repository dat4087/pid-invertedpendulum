# S001.WS04 — Foundation freeze review

Decision: `CorrectionRequired`

## Reviewer independence and authority

- Reviewer: independent review agent assigned to `S001.WS04`
- Relationship to implementer: did not author the WS01–WS03 candidate
- Review-only authority: inspect the exact dirty-tree candidate, replay checks,
  create disposable local evidence, read the configured Mac-local DVC remote, and
  write this review record
- Actions not authorized: implementation repair, dependency installation, hardware,
  external archive mutation, commit, push, publication, or promotion

## Exact candidate boundary

- Sprint/workstream: `S001.WS01` through `S001.WS03` at base commit
  `36f8006071aa8ccd83a31fb5358a86bf6caad20a`
- Tracked dirty-tree binary-diff SHA-256, excluding this review:
  `2f4a78b83c31c66a90be1fee06c1a117bc6a3ad136b063737ad01520b126131c`
- Untracked-candidate manifest SHA-256: 18 lexically ordered paths, each represented
  by its content SHA-256 and repository-relative path, then hashed as one document:
  `4207fe03bebedd8cb935c7738792810191592bd2a57ef64ce6ae537358d4d62e`
- Inventory boundary: 1,250 files, 403 retained sources,
  complete-enumeration SHA-256
  `274d5a0b4e50ea1ced3403e453ddab3685c38b04ca4badc582f4b38ced62b1d2`,
  retained-list SHA-256
  `68d0d5c59b40fb7c068dc853b9bf60d6353e204283efa22e2bb8eb2552f3c352`
- DVC directory object: `e699cc0eed2c4d9d870943ea5e2834a8.dir`; pointer-file
  SHA-256 `17582d11a6d11c92ec88bfc674909244936922db411234a26864596703de9b61`
- Dataset artifacts:
  - source inventory SHA-256
    `0d70fb8493288a788ba6d0194cbc246725c3dfef6399d3aeafe83bb5f9ba39a1`
  - archive index SHA-256
    `735731a0b1b4bc113c75fe04adf8e5a51661dc15262d0414426e615b3b35eb22`
  - existing-results manifest SHA-256
    `ee82ce88177cbb7aab05c55f91b977ee6cada4232cb070c1ece0882498a2ea48`
  - dataset schema SHA-256
    `97543a65974890710b7d15d93b444c11ff1fa34013fd3b9db16bda578d01bcc1`
  - run-record schema SHA-256
    `614059913b79bc5cdb196ce45546ce353a2de99f5ed4dadbe39d9abf1f6f186b`
- Rollout artifacts:
  - rollout contract SHA-256
    `af1458b6f5a70ff14f62cbe6b8f87a705a59fb9cd8182288c2ea467810884d74`
  - fixture SHA-256
    `4bbdb4226b896f0303b0b51b076421ab82402086262c43443af16d19f2acd2a7`
  - reference implementation SHA-256
    `9ee18e520fe3bc9cfca666441a79ebe82e9da2891ba3148fc43c91c4efdd1898`
  - generator SHA-256
    `c35cbd1d7b7eaad9f0619b8b570f2a2603bc37a1aca037d7e5d036fa750c6637`
- Dataset split identity: every retained legacy source is `unassigned` and
  `inspected`; no physical holdout is claimed.

The candidate boundary includes the new DVC pointer but not the ignored restored raw
directory, local DVC cache, or private remote path. Those are evidence checked
against the pointer and inventory hashes rather than proposed Git content.

## Claims and gates reviewed

- Complete and retained inventory boundaries
- Physical-versus-nonphysical selection rule
- Physical-source custody, inspection state, and DVC retrieval claim
- Dataset/run schema validation and inventory binding
- Scalar rollout semantics, fixture provenance, coverage, tolerances, and mutations
- Claim bounds, including absence of suitability, physical-accuracy, holdout,
  backend-selection, and promotion claims

## Checks replayed

| Check | Command/method | Result |
| --- | --- | --- |
| WS01 focused tests | `pixi run python -m pytest -q tests/data/test_data_inventory.py` | Pass: 7 |
| WS02 focused tests | `pixi run python -m pytest -q tests/data/test_dataset_contract.py` | Pass: 7 |
| WS03 focused tests | `pixi run python -m pytest -q tests/rollout/test_reference_fixtures.py tests/rollout/test_reference_mutations.py` | Pass: 9 |
| Repository checks | `pixi run check` | Pass: 318 Python, 17 native, and 50 runtime-integration tests; 7 skipped |
| Live inventory replay | Rebuilt the inventory from `results/` and compared summary, complete file records, retained sources, and both boundary hashes | Pass: exact equality for 1,250/403 boundary |
| Clean DVC retrieval | Initialized a temporary no-SCM DVC workspace with zero cache files, configured the authorized Mac-local remote, copied only the candidate pointer, and pulled | Pass: DVC fetched 405 objects and restored 404 files |
| Restored-source integrity | Independently SHA-256 verified every inventory source in the clean workspace | Pass: all 403 source hashes; extra file was `bundle-index.yaml` |
| Personal-path scan | Scanned candidate manifests, schemas, inventory documentation, and DVC pointer for personal paths/account identifiers | Pass |
| Diff hygiene | `git diff --check` before this review file | Pass |

The common `pixi run check` command appears in all three implementation prompts; one
complete replay exercises the identical command rather than repeating the same
80-second suite three times.

## Reviewer-selected adverse testing

| Attack | Method and result |
| --- | --- |
| Omitted result file | Recomputed the complete inventory from the live `results/` tree and required equality of every file record, every retained source, and both boundary hashes. Current candidate passed. |
| Synthetic JSONL presented as hardware | Created a valid JSONL containing all required semantic keys but explicit `backend: sim`. `inspect_hardware_signature()` returned `matches=True`; adverse test failed as required to expose a defect. The current inventory contains two real instances of the same defect. |
| Unverified archive presented as reproducible | Started with an empty DVC cache and pulled through the authorized local remote, then verified all source hashes. The exact candidate retrieval claim passed; no network or remote write was used. Existing boundary-mismatch test also rejects an archive index for different retained bytes. |
| Inspected data relabeled holdout | Replayed `test_inspected_holdout_and_personal_paths_are_rejected`; the validator rejected the mutation. |
| Wrong state order/sign/timing/decision | Replayed all five rollout mutation tests; every mutation was rejected. |
| Expected output or tolerance edited without regeneration | An in-memory expected-objective edit failed replay. A tolerance-only edit differed from byte-identical generator output, so the regeneration check rejected it. |

## Findings

| Severity | Finding and evidence | Required correction |
| --- | --- | --- |
| Blocking | The physical-record signature tests only the presence of identity keys, not their values. A synthetic log with `backend: sim` is accepted. The exact candidate consequently retains `m1-first-connected-candidate-preview-v2/bundle/records.jsonl` (`23af2b...510eb`, 77,928 bytes) and `m1-first-connected-candidate-preview/bundle/records.jsonl` (`0f5720...fb2f`, 78,163 bytes) as physical raw sources. Both restored records explicitly contain `backend: sim`. This makes the retained hash, DVC archive, `PhysicalRaw` manifest, source counts, and custody claim incorrect. | Make the hardware signature require an allowlisted physical runtime/backend value or other affirmative acquisition identity, and add the required synthetic-impostor negative test. Regenerate the complete/retained inventory, manifest, archive payload/index, DVC pointer, documentation, hashes, and any affected counts. Do not silently delete the synthetic records; enumerate them with the proper exclusion/evidence class. |
| Blocking | The rollout contract declares batch state shape `[batch, time, 4]`, while the generator, fixture, and verifier freeze `batch_state: ["batch", 4]`. The latter appears to describe an input state rather than a rollout trajectory, but the name does not say so. Freezing both would give later backends two incompatible shape authorities. | Choose and name separate input and rollout-output shapes, make the contract/generator/fixture/verifier agree, and add a mutation test for the time dimension and ordered batch output. |
| Blocking | The generated `existing_results.yaml` reports every source as `archived`, but its dataset-level `archive_state` remains `local-only-pending-dvc-migration`. The documentation and clean retrieval show migration completed. This is internally contradictory retained metadata. | Regenerate or correct the adapter so source-level and dataset-level archive disposition agree, then add a consistency test tying `archive_state` to source access states and the reviewed archive index. |
| Blocking | WS01 says tests reject archive claims lacking a successful retrieval/hash test, but there is no committed-inventory validator. `_apply_archive_index()` accepts any matching retained-boundary hash plus nonempty pointer/hash/date strings; a fabricated but unreachable archive index can mark every source `archived`. The exact archive passed this review's external pull, but the required negative behavior is not maintained by the candidate tests. | Add inventory validation that rejects `archived` without a reviewed retrieval identity and consistent verified hashes, and add a negative test for a matching-boundary but unverified/unreachable claim. Keep actual I/O verification in review rather than making unit tests depend on the private remote. |
| Major | `Sprint.yaml` still marks WS01–WS03 `Planned`, while their specifications and the sprint table mark them `Review`. Machine-readable and human-readable work state disagree at this freeze boundary. | Make `Sprint.yaml` statuses match the workstream files and sprint table before successor review. |
| Major | `existing_results.yaml` records only base commit `36f8006...` as its inventory repository revision even though neither the generator nor inventory exists in that commit. The review can identify the dirty candidate using the hashes above, but the retained manifest cannot. | Record a reproducible candidate implementation identity appropriate for an uncommitted boundary, or regenerate the manifest after an authorized commit and make the final review bind the committed artifact. Do not imply that the base commit contains these artifacts. |
| Major | The stated tolerance derivation is only a qualitative assertion about “conservative multiples” of binary64 epsilon. It supplies no operation-count/error bound or measured same-semantics cross-implementation evidence that explains `5e-12` versus `5e-10`. The values are frozen before accelerated results, which is good, but the required derivation is not independently auditable. | Add a compact derivation or pre-backend numerical sensitivity study explaining each tolerance and why it is tight enough to detect meaningful drift. Preserve exact discrete decisions. |
| Advisory | The archive's clean pull requires a configured local remote whose path is intentionally untracked. The documentation says “on a configured Mac” but provides no PII-free setup/check procedure for determining that configuration exists before `dvc pull`. | Document a PII-free local-remote configuration check and setup placeholder without committing a personal path. |

## Evidence and claim audit

- Supporting evidence retained: focused/full test results, exact inventory replay,
  successful empty-cache DVC pull, 403 source hash verifications, reference fixture,
  mutation tests, and artifact hashes above
- Contradicting/negative evidence retained: synthetic-impostor adverse failure, two
  actual synthetic sources misclassified as physical, batch-shape contradiction,
  archive-state contradiction, and missing archive-claim validation
- Holdout custody valid: no holdout is claimed; all retained legacy groups are
  `unassigned` and `inspected`
- Limitations and nonclaims visible: suitability, physical truth, calibration,
  representativeness, model accuracy, and later-sprint authorization are disclaimed
- Promotion state distinct from work/experiment state: yes; no model, backend,
  dataset suitability conclusion, or runtime is promoted

## Physical-input disposition

The DVC mechanism itself demonstrated local reproducibility: a clean workspace with
an empty cache retrieved the exact directory object and all 403 currently claimed
source hashes. The candidate cannot receive `ReproduciblePhysicalInputs`, however,
because its claimed physical source set includes two synthetic logs. The disposition
remains correction required rather than `PhysicalInputsUnavailable`: availability
was proven, but evidence classification and all hashes derived from that boundary
must be corrected and independently replayed.

## Decision

`CorrectionRequired`. WS01–WS03 are not frozen, and WS05 integration must not begin.
The exact DVC retrieval claim and most contract mechanics are reproducible, but the
physical evidence boundary is false and the rollout batch shape has conflicting
authorities. Repair requires a changed inventory/archive/manifest and a changed
rollout contract/fixture, so a successor S001.WS04 review of the complete corrected
candidate is mandatory.

This decision authorizes no repair, hardware action, later sprint, scientific data
use, promotion, commit, push, publication, or external archive mutation.

---

# Successor review — corrected WS01–WS03 candidate

Successor decision: `CorrectionRequired`

This section is the mandatory successor review of the corrected candidate. The
original review and its `CorrectionRequired` decision above are preserved as review
history. This reviewer did not author WS01–WS03 and performed no implementation
repair.

## Successor candidate boundary

- Base commit: `36f8006071aa8ccd83a31fb5358a86bf6caad20a`
- Tracked binary-diff SHA-256, excluding this review file:
  `8f62adb0ecc89952b290df5ce75ecb42a8a567aee80cb11c1e23a786f3438e99`
- Canonical untracked manifest: 18 lexically ordered entries formatted as content
  SHA-256, two spaces, repository-relative path, and newline; manifest SHA-256:
  `56583470a42d75d8d6e447d121c2b8ed8657823482559a352830a8a0ecabc049`
- Inventory boundary: 1,250 files and 401 retained sources; complete-enumeration
  SHA-256 `274d5a0b4e50ea1ced3403e453ddab3685c38b04ca4badc582f4b38ced62b1d2`;
  retained-list SHA-256
  `ef01398b78bf77b4438ee19c378bbecc7ba5fbbba68084aef841da4b681edee0`
- DVC directory object: `76dc556ff2a7117e0e07d8287fc98fd2.dir`; pointer
  SHA-256 `e0a44801e76c97f1ea35c6e3b7a866e1a46dac465589170b2d0699d9f1037105`
- Dataset artifacts: inventory
  `4c4c9be7c4fdf9d4be15f1172d4bf73d492f2b4404f9490fca37fc12977348ae`,
  archive index
  `e4f89eaf95ba274ee665a3b0656e7992601cc3b609994aa467a11f0b82ec6341`,
  manifest
  `517a7f5bb4bb710a31b3d3680b713bd7b6452f4c25cc26370de1a48cda52a432`,
  dataset schema
  `97543a65974890710b7d15d93b444c11ff1fa34013fd3b9db16bda578d01bcc1`,
  and run schema
  `614059913b79bc5cdb196ce45546ce353a2de99f5ed4dadbe39d9abf1f6f186b`
- Rollout artifacts: contract
  `e622bceb3c0d1397bb8151c1d48d987fe8eb45621902a130c7ab410bac29c4bf`,
  fixture `5b7cc47a72fbb0828cd740339d5b289dfe3b1584c336fd755866203984dbfa3d`,
  implementation
  `3a3313e095a2e5993541f6516f2c4b1372197ed1b3bffa5ebb7b23a2faba8da8`,
  and generator
  `af5e643284b7aac31881486cc0ce7ee80475952c160831e113c0ec50dea928fd`
- Manifest implementation identity:
  `git:36f8006071aa8ccd83a31fb5358a86bf6caad20a+s001-content:2767752a2a2bd0a7f960232339b8ed0c28861d35716d5d2ec1fc6f6093d7fe1a`
  regenerated exactly from the two implementation files and two governing schemas.

The ignored restored payload, DVC cache, and machine-local remote path remain
evidence rather than candidate Git content. Every retained source remains
`unassigned` and `inspected`; no physical holdout is claimed.

## Successor checks and adverse tests

| Check | Result |
| --- | --- |
| WS01 focused tests | Pass: 9 |
| WS02 focused tests | Pass: 8 |
| WS03 fixture and mutation tests | Pass: 10 |
| `pixi run check` | Pass: 322 Python, 17 native, and 50 runtime-integration tests; 7 skipped |
| Independent live inventory rebuild | Pass: exact object equality at 1,250 files and 401 retained sources |
| Clean no-SCM DVC pull with initially empty cache | Pass: 403 objects fetched, 402 files restored, including `bundle-index.yaml` |
| Restored-source integrity | Pass: all 401 inventory SHA-256 values matched |
| Candidate manifest regeneration | Pass: exact equality, including computed dirty-candidate identity |
| Personal-data scan | Pass: only generic prohibited-path strings in validator code and negative tests; no personal identity or path in candidate records |
| Diff hygiene | Pass before appending this successor review |

The omitted-file attack is rejected by exact live-inventory equality. A pure
`backend: sim` impostor is rejected. A fabricated archive claim lacking the
maintained retrieval-verification identity is rejected. Inspected data relabeled as
holdout is rejected. State-order, action-sign, one-step timing, objective-term, and
terminal-decision mutations are rejected. Batch-axis mutation and byte-identical
fixture regeneration also pass. Archive-state consistency and candidate-identity
regeneration pass.

One additional reviewer-selected attack fails: a three-record JSONL containing a
complete `backend: blue` telemetry record followed by `backend: sim` is accepted as
physical. `inspect_hardware_signature()` exits as soon as the semantic fields are
complete, after two records, so it never observes the simulator marker in the third
record. The returned result reports `matches=True` and
`simulated_backend=False`. An independent full-file scan of all 401 currently
retained sources found only `blue` backend values, so this defect does not identify
a simulator record in the corrected payload; it does leave the selection contract
and its required non-hardware rejection incomplete.

## Disposition of original findings

| Original finding | Successor disposition |
| --- | --- |
| Two simulator logs classified `PhysicalRaw` | Corrected for the current boundary: both are excluded and retained count is 401. Superseded by the new mixed-backend blocker below. |
| Conflicting batch shapes | Corrected: input and rollout shapes are separately named, agree across contract/fixture/verifier, and have a batch-axis mutation test. |
| Contradictory dataset archive state | Corrected: dataset and source states agree and a negative consistency test is maintained. |
| No maintained rejection for unverified archive claims | Corrected: the verification identity and count are validated and the negative test passes; actual clean retrieval also passed. |
| Sprint YAML status mismatch | Corrected: WS01–WS03 are consistently `Review`. |
| Manifest identified only the base commit | Corrected: the content-derived identity is deterministic, independently reproduced, and regenerates the manifest exactly. |
| Tolerance derivation not auditable | Corrected: the contract now records operation budgets, binary64 bounds, horizon scaling, and fixed tolerances. |
| No PII-free local DVC setup/check guidance | Corrected: the inventory documentation gives a local-only check and placeholder setup without a personal path. |

## New finding and required correction

| Severity | Finding | Required correction |
| --- | --- | --- |
| Blocking | Hardware classification stops before the declared 256-record inspection limit once positive fields are complete. A later explicit simulator identity is therefore ignored, and the required adverse non-hardware test covers only a pure simulator file. This can silently admit mixed or concatenated simulation evidence in a later regeneration. | Inspect the full declared record window before deciding, make any simulator identity within that window disqualifying, and add a mixed `blue`-then-`sim` regression test. Regenerate the inventory and dependent artifacts even if their bytes remain unchanged, then obtain another successor review. |

## Physical-input disposition, decision, and boundary

The corrected payload is available and byte-reproducible: clean retrieval restored
all 401 current sources and every hash matched. A full independent backend-value
scan found no mixed source in that payload. Nevertheless, WS01's classifier cannot
be frozen while it accepts the required mixed-backend adverse case. The disposition
for this review is therefore reproducible current bytes but `CorrectionRequired`
for the physical-evidence selection contract.

WS01–WS03 are not frozen and WS05 must not begin. This decision does not authorize
repair, hardware use, scientific suitability claims, holdout use, model/backend or
controller promotion, commit, push, publication, or external archive mutation. A
future `Pass` would freeze these artifacts only for S001.WS05; it would not complete
S001 or authorize a later sprint.

---

# Second-successor review — complete-window classifier correction

Second-successor decision: `Pass`

This is the mandatory review of the correction requested by the successor review
above. Both earlier `CorrectionRequired` decisions remain preserved as history. The
reviewer did not author or repair WS01–WS03 and changed only this review record.

## Exact reviewed boundary

- Base commit: `36f8006071aa8ccd83a31fb5358a86bf6caad20a`
- Tracked binary-diff SHA-256, excluding this review file:
  `8f62adb0ecc89952b290df5ce75ecb42a8a567aee80cb11c1e23a786f3438e99`
- Canonical 18-entry untracked-file manifest SHA-256, excluding this review and
  using the format defined in the successor review:
  `35122f8d2b9da796357560fbcbfbe37e9af092cdc1c650a3413a8199837cbc36`
- Inventory artifact SHA-256:
  `f06b12158358d9d3ad8269695153eb2ea6272b3508b2b172d519a4c12f0a2b15`
- Inventory implementation SHA-256:
  `3498c3c0ba86d2c0412f9ba986854b44f02b48e537a6755728fcfb019517aeb2`
- Inventory tests SHA-256:
  `b68b6628f3c72786dbffb55a2e2a37004176bbdbab85d34a54f4601de8906e19`
- Existing-results manifest SHA-256:
  `355752e246b7b665b83f781cb836c56a4a4ec37b9924ac61f142313ac6de845e`
- Manifest implementation identity:
  `git:36f8006071aa8ccd83a31fb5358a86bf6caad20a+s001-content:519c877b85534ddbffe51d4fb9ce6ce8ca1b545817a2f177d9f0b21e2240c500`
- Archive index SHA-256:
  `e4f89eaf95ba274ee665a3b0656e7992601cc3b609994aa467a11f0b82ec6341`
- DVC pointer SHA-256:
  `e0a44801e76c97f1ea35c6e3b7a866e1a46dac465589170b2d0699d9f1037105`
  for directory object `76dc556ff2a7117e0e07d8287fc98fd2.dir`
- Unchanged inventory boundary: 1,250 files and 401 retained sources;
  complete-enumeration SHA-256
  `274d5a0b4e50ea1ced3403e453ddab3685c38b04ca4badc582f4b38ced62b1d2`;
  retained-list SHA-256
  `ef01398b78bf77b4438ee19c378bbecc7ba5fbbba68084aef841da4b681edee0`

The previously reviewed schema and rollout hashes remain unchanged: dataset schema
`97543a65974890710b7d15d93b444c11ff1fa34013fd3b9db16bda578d01bcc1`,
run schema
`614059913b79bc5cdb196ce45546ce353a2de99f5ed4dadbe39d9abf1f6f186b`,
rollout contract
`e622bceb3c0d1397bb8151c1d48d987fe8eb45621902a130c7ab410bac29c4bf`,
fixture `5b7cc47a72fbb0828cd740339d5b289dfe3b1584c336fd755866203984dbfa3d`,
reference implementation
`3a3313e095a2e5993541f6516f2c4b1372197ed1b3bffa5ebb7b23a2faba8da8`,
and generator
`af5e643284b7aac31881486cc0ce7ee80475952c160831e113c0ec50dea928fd`.

## Correction and evidence

`inspect_hardware_signature()` no longer exits when its positive semantic fields
first become complete. It scans the full declared window of up to 256 parsed
records, records any observed `backend: sim`, and requires
`not simulated_backend` for a physical match. The maintained
`test_hardware_signature_rejects_late_mixed_simulator_identity` places a simulator
identity after complete valid Blue telemetry and proves the mixed file is rejected.

The reviewer additionally placed the simulator identity in parsed record 256. The
result reported `parsed_records=256`, `physical_backend=True`,
`simulated_backend=True`, and `matches=False`. This verifies the end of the declared
window, rather than only the shorter maintained fixture.

| Check | Result |
| --- | --- |
| WS01 focused tests | Pass: 10 |
| WS02 focused tests | Pass: 8 |
| WS03 fixture and mutation tests | Pass: 10 |
| Independent live inventory regeneration | Pass: exact artifact equality; unchanged 1,250/401 boundary and boundary hashes |
| Existing-results regeneration and content identity | Pass: exact artifact equality under the new implementation identity |
| Full backend-value scan of retained live sources | Pass: all 401 sources scanned; no backend value other than `blue` observed |
| `pixi run check` | Pass: 323 Python, 17 native, and 50 runtime-integration tests; 7 skipped |
| `git diff --check` before this section | Pass |

The DVC pointer, directory object, archive index, retained-list hash, and all 401
source hashes are unchanged from the immediately preceding review. That review's
clean no-SCM, empty-cache retrieval restored 402 files and independently verified
every retained source. Because neither archive identity nor source membership or
bytes changed, that retrieval evidence remains directly applicable; no archive
write or weaker availability inference was used here.

## Finding disposition and decision

The sole successor-review blocker is resolved. The implementation now scans the
entire declared window, the maintained adverse test rejects a late mixed simulator
identity, the reviewer-selected record-256 attack is rejected, and regenerating the
live inventory produces the same physical-source boundary. No new blocking, major,
or advisory finding was identified.

`Pass`. WS01–WS03 and the exact hashes above are frozen for S001.WS05 integration.
Every retained source remains `unassigned` and `inspected`; no holdout, scientific
suitability, calibration validity, representativeness, or physical-model accuracy
claim is created. This pass does not complete S001 or authorize hardware, external
archive mutation, later sprints, model/backend/controller promotion, commit, push,
publication, or any other side effect.
