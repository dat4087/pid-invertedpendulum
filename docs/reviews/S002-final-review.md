# S002 independent final qualification review

Disposition: `Pass`

## Review identity and independence

I reviewed the exact committed candidate
`3cb6eff0a399fead48ed765620ff113251549836`. The worktree was clean before
review. I did not author S002.WS01 through S002.WS05, did not repair candidate
artifacts, and used only committed inputs plus disposable in-memory or temporary
test evidence.

The reviewed evidence identities were:

- protocol `s002-physical-dataset-qualification-v1`, canonical SHA-256
  `cd50f54f1b7d907e66ccf333783039a735f355771d7db6a62333c0067d057986`,
  file SHA-256
  `3649e4bbf74aaef6cd1f0254c7cc05911ff8e03391fd57d6dc744d221f7323a3`;
- annotated dataset `s002-annotated-windows-v2`, file SHA-256
  `487b20be6cd7c4312352a03fe24e8249681b02879ad0da820e6b0ac73effc309`,
  covering 401 sources and 23 related acquisition groups;
- qualification summary `s002-physical-dataset-qualification-summary-v2`, file
  SHA-256
  `e7fb14eb39b13ac7175cb250abeee1a7f73960ff0b002c2eb4e09722ec4aaa98`;
- acquisition plan `s002-data-gap-and-holdout-v1`, file SHA-256
  `fd6e63977bef91de72eddf0cbdf1f9b399a9ad3f48ccf2e5659ae037390e8a46`.

The plan binds these inputs by their committed hashes. Regeneration reported audit
content SHA-256
`3dcf44f1fe6bd306ca3d65dd3cbf5ad70eadea01bdd709b0ce6c49f7a9ce627a`
and decision content SHA-256
`70ff3dd7cca3c9764ca581465973c31179a50f6cc80fe01eaa79d5be158c7e8d`.

## Commands replayed

- `pixi run s002-qualification`: passed; the complete evidence chain regenerated
  and all 54 focused tests passed.
- `pixi run check-docs`: passed.
- `pixi run check`: passed with 392 Python tests passed, seven skipped, all 17
  native tests passed, and all 50 runtime-integration tests passed.
- A targeted adverse suite of 12 named data tests passed.
- The committed acquisition plan validated against
  `s002_data_gap_matrix.schema.json`; a disposable copy with the stopping-rule
  field removed was rejected.

I also deliberately reviewed the modified qualification source, tests, schemas,
and reports for comment and docstring quality. Public contracts, provenance and
custody assumptions, units/timing-sensitive behavior, failure behavior, and the
purpose of non-obvious tests are documented consistently with observed behavior.

## Adverse review

| Attack | Result |
| --- | --- |
| Substitute the protocol identity or alter a consequential frozen rule | Rejected by identity binding and protocol validation. |
| Omit a frozen source/input or a source/window disposition | Rejected by frozen-input and complete-boundary checks. |
| Change or remove raw source bytes | Rejected by source SHA-256 verification; repeated audit preserved raw bytes. |
| Split one related group across roles | Rejected by the group-assignment validator. |
| Relabel inspected evidence as holdout | Rejected; all existing groups remain inspected and none is holdout. |
| Present assumed voltage or estimated state as measured evidence | Rejected by complete-history/horizon provenance and validity checks. |
| Substitute a large sample count for independent-group coverage | Rejected; a one-group, one-million-window fixture failed the group gate. |
| Infer calibration from repository-wide values or SI-looking fields | Rejected; absent source calibration remains raw-coordinate-only and unbound parameters remain unavailable. |
| Hide a failed gate through aggregation | Rejected; regenerated per-tuple evidence retains every failure code, and all 60 tuples remain failed. |
| Widen a reduced or failed scope downstream | Rejected by exact decision dimensions and the blocked S003 entry scope. |
| Remove measurable acquisition stopping rules | Rejected by the acquisition-plan schema. The committed rules state metrics, numeric or mechanically decidable thresholds, pass actions, and failure actions. |

## Findings

The frozen protocol was preserved. Source hashes, source/window lineage, compact
window checksums, raw-byte immutability, complete-window voltage provenance, exact
missingness, and group-indivisible split custody are reproducible. Reports and
machine-readable artifacts agree that all 60 evaluated tuples failed; no failed
gate is converted into a passing aggregate or prose claim.

There are **no supported qualified or reduced tuples**. The correct S002
disposition is `DataInsufficient`. The useful but nonqualifying evidence includes
detached motor/arm windows with complete measured-voltage sequences and zero raw
contract missingness, but only four independent detached groups and no
source-specific calibration or complete physical-parameter binding. Existing data
contains no untouched holdout.

The ranked experiment priorities are coherent and close the observed gaps in
dependency order:

1. `S002-A00`: freeze calibration and physical-parameter profiles.
2. `S002-A10`: acquire motor/arm fit and development groups.
3. `S002-A11`: evaluate a frozen motor/arm candidate using validation and sealed
   holdout groups.
4. `S002-A20`: acquire attached swing-up, capture, and balance fit/development
   groups.
5. `S002-A21`: evaluate the frozen attached candidate using validation and sealed
   holdout groups.

The future allocation is internally consistent: 20 indivisible groups comprise
ten fit, two development, four validation, and four holdout groups. Existing
inspected groups cannot enter the holdout. Future holdouts remain valid only while
their outcomes stay unread before the stated release conditions; contamination
requires replacing the complete group.

## Blocked scope and nonclaims

This pass accepts the S002 evidence, its `DataInsufficient` conclusion, and its
planning artifacts. It does not qualify a physical dataset or model. Physical
physics-plus-residual training claims, physical validation/holdout claims,
capture/balance model promotion, and deployment remain blocked until the planned
calibration, acquisition, validation, and custody gates pass.

This review does not authorize S003, hardware operation, data collection, DVC or
archive mutation, training, controller/model promotion, publication, commit, or
push. Synthetic software-pipeline work and clearly labeled exploratory analysis of
already inspected data remain permissible under their separate authority.
