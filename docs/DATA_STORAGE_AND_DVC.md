# Experimental data storage and DVC workflow

Status: authoritative storage workflow; dataset scientific use remains governed by
the dataset-custody policy.

## Table of contents

- [1. Goals](#1-goals)
- [2. Storage layers](#2-storage-layers)
- [3. Directory and artifact model](#3-directory-and-artifact-model)
- [4. Clean-clone behavior](#4-clean-clone-behavior)
- [5. Legacy-data migration](#5-legacy-data-migration)
- [6. Future experiment workflow](#6-future-experiment-workflow)
- [7. Dataset revisions and holdouts](#7-dataset-revisions-and-holdouts)
- [8. Remote storage and credentials](#8-remote-storage-and-credentials)
- [9. Backup and retention](#9-backup-and-retention)

## 1. Goals

Preserve irreplaceable physical measurements as immutable, content-addressed
artifacts without putting large data in Git. A clean clone must run source tests and
simulation smoke tests without physical data, while an authorized user can retrieve
an exact named dataset and verify every byte.

The repository currently has roughly 1 GiB of ignored `results/` content containing
raw measurements, simulation output, reports, progress records, plots, and derived
analysis. Presence on one workstation is not reproducibility.

## 2. Storage layers

| Layer | Contents | System |
| --- | --- | --- |
| Source repository | Schemas, manifests, DVC pointer files, experiment specifications, annotations, small reference fixtures | Git/GitHub |
| Canonical data | Immutable physical measurements, valuable source media, retained derived datasets | DVC cache plus private object-store remote |
| Regenerable output | Plots, animations, reports, temporary analysis, model caches, build products | Ignored local directories |

DVC tracks content hashes and retrieval. It is not a substitute for manifests,
scientific lineage, access control, or an independent backup.

## 3. Directory and artifact model

```text
data/
  raw/          # immutable finalized physical experiment bundles
  external/     # retained third-party/source media
  derived/      # versioned processed datasets with complete lineage
  manifests/    # Git-tracked dataset selections and metadata
results/        # ignored regenerable or not-yet-curated working output
```

A finalized physical bundle has this logical content:

```text
data/raw/<experiment-id>/
  raw.jsonl.zst
  run-record.yaml
  annotations.yaml
  configuration/
  checksums.sha256
```

Raw samples are never edited. A correction creates a derived artifact linked to the
raw hash. Bundle records distinguish measured, commanded, estimated, derived, and
simulated quantities and contain no personal identifiers or absolute personal paths.

## 4. Clean-clone behavior

Source-only reproduction requires no DVC remote or physical data:

```bash
git clone <repository>
pixi install
pixi run check
pixi run model-learning-smoke
```

After a private remote is configured and access is authorized, data-enabled
reproduction uses:

```bash
pixi run data-pull
pixi run validate-dataset -- <manifest>
```

The second command is a planned S001 deliverable. DVC must verify downloaded object
hashes before analysis. Normal setup never downloads the entire archive implicitly.

## 5. Legacy-data migration

Migration uses two deterministic inventories:

1. Enumerate every regular file below `results/`, recording relative path, size, and
   SHA-256. This complete snapshot prevents silent cherry-picking.
2. Select candidate physical evidence only through declared path/format rules and a
   named hardware-record signature. Everything else receives a deterministic
   exclusion category such as simulated, derived report, plot/media, progress,
   duplicate, incomplete, or unknown.

Record both the complete-enumeration hash and retained-candidate hash. Candidate
evidence is then classified:

| Tier | Meaning | Default treatment |
| --- | --- | --- |
| A | Physical evidence with adequate provenance | Preserve and make available to reviewed datasets |
| B | Useful physical evidence with known metadata limitations | Preserve; restrict claims and record limitations |
| C | Historical/reference-only evidence | Preserve when inexpensive; exclude by default from scientific datasets |
| D | Regenerable, duplicate, incomplete, or disposable output | Exclude from canonical storage after review |

Deduplicate by content hash, while preserving all source-path aliases in the
inventory. Previously inspected evidence may be fit, development, or validation
data, but never an untouched holdout.

## 6. Future experiment workflow

1. Commit or otherwise freeze the experiment specification.
2. Execute under the applicable hardware authorization and safety procedure.
3. Finalize the immutable experiment bundle.
4. Validate schema, timing, required signals, quality flags, and checksums.
5. Compress large JSONL telemetry with Zstandard without discarding information.
6. Add the bundle to DVC and push it to the authorized private remote.
7. Commit the DVC pointer, run record, manifest revision, and annotations to Git.
8. Generate plots and reports from the archived bundle rather than treating them as
   the evidence source.

An experiment is not retained successfully until another clean workspace can pull
the bundle and verify its hash.

## 7. Dataset revisions and holdouts

Datasets are named immutable selections of experiment-bundle hashes, for example
`legacy-characterization-v1` or `capture-validation-v1`. Changing membership or
annotations creates a new revision. Manifests record grouping, split assignment,
prior use, exclusions, permitted use, and derivation lineage.

Use separate fields:

- `split_role`: `fit`, `development`, `validation`, `holdout`, or `unassigned`;
- `inspection_state`: `untouched`, `inspected`, or `contaminated`.

Only newly reserved related-run groups whose outcomes have influenced no decision
may be labeled an untouched holdout.

## 8. Remote storage and credentials

The repository is initialized for DVC. A developer may begin with a local directory
outside the Git checkout:

```bash
mkdir -p <local-archive-directory>
pixi run dvc remote add --local -d local-archive <local-archive-directory>
```

`--local` writes the path to ignored `.dvc/config.local`; personal paths do not enter
Git. This is the current initial-development arrangement. It supports local content
versioning but does not make data available to another computer and does not protect
against loss of the Mac or its storage device.

When collaboration or independent recovery is needed, add institutional object
storage or a private S3-compatible bucket such as AWS S3, Backblaze B2, or
Cloudflare R2.

Commit only the non-secret remote URL/configuration. Store credentials in the
provider credential mechanism or `.dvc/config.local`, which is ignored by Git.
Successful pull into a clean workspace followed by hash verification is required
before any source is classified `archived` or `ReproduciblePhysicalInputs`.

Until that test passes, existing physical files remain `local-only` or
`unverified-archive`; S002 physical analysis stays blocked.

## 9. Backup and retention

Canonical physical data require at least the private DVC object store and one
independent local or institutional backup. Git-tracked manifests and hashes permit
verification but cannot recover missing bytes. Deletion and retention changes follow
dataset policy and require exact-target review; DVC garbage collection must never be
used as an undocumented retention policy.
