# Dataset Custody and Holdout Policy

Status: active policy for physical and synthetic evidence.

This policy prevents data leakage, unverifiable transformations, and synthetic
evidence from being mistaken for physical validation.

## Table of contents

- [1. Dataset classes and split roles](#1-dataset-classes-and-split-roles)
- [2. Manifest and provenance requirements](#2-manifest-and-provenance-requirements)
- [3. Raw-data immutability and derived data](#3-raw-data-immutability-and-derived-data)
- [4. Holdout custody and contamination](#4-holdout-custody-and-contamination)
- [5. Synthetic data and domain randomization](#5-synthetic-data-and-domain-randomization)
- [6. Storage, privacy, and retention](#6-storage-privacy-and-retention)
- [7. Review and audit](#7-review-and-audit)

## 1. Dataset classes and split roles

Every maintained dataset records its evidence class:

- `PhysicalRaw`: immutable samples acquired from the mechanism;
- `PhysicalDerived`: deterministic windows, resampling, labels, or features with
  lineage to raw records;
- `Synthetic`: simulator-generated states, trajectories, perturbations, or labels;
- `Hybrid`: physical starting conditions/actions combined with simulated
  continuations, identifying each boundary.

Every run or independent acquisition group receives exactly one split:

| Split | Permitted use |
| --- | --- |
| `fit` | Parameter estimation and model training. |
| `development` | Architecture, feature, loss, threshold, and hyperparameter choices. |
| `validation` | Selection among frozen candidates; consultations are recorded. |
| `holdout` | Final evaluation of a frozen candidate and predeclared claim. |

Split by complete physical run or another predeclared independent group, not
random adjacent samples from the same trajectory. Correlated synthetic seeds and
perturbations likewise remain in one split.

## 2. Manifest and provenance requirements

Each dataset has a versioned manifest under `config/datasets/` once schemas are
implemented. Until then, the experiment specification carries the same fields:

- identity, revision, evidence class, description, and owner;
- source paths or archive identifiers and content hashes;
- acquisition experiment/configuration and repository revision;
- anonymous hardware, calibration, software, and binary identifiers;
- coordinates, units, clocks, and synchronization uncertainty;
- raw schema, fields, quality flags, gaps, and exclusions;
- split role for every run/group and assignment reason/date;
- deterministic derivations and source-record indices;
- license, privacy, retention, and access restrictions; and
- permitted and prohibited uses.

Names, usernames, home paths, SSH details, credentials, and unrelated machine
metadata do not enter repository manifests or reports.

## 3. Raw-data immutability and derived data

Never edit raw records in place. Corrections are overlays or new derived revisions
that preserve original bytes. Every derived sample traces to a source bundle and
record indices or time interval.

Filtering, unwrapping, interpolation, resampling, dead-zone exclusion, estimator
replay, normalization, windowing, and label construction are versioned operations.
Their parameters are part of derivation identity. Manual exclusions retain the
source and reason. Calibration changes create a new derived revision instead of
rewriting prior raw values.

## 4. Holdout custody and contamination

Freeze holdout membership before candidate fitting or selection. Consequential
model/controller holdouts receive independent custody review. Integrity and schema
may be checked without examining performance outcomes.

A holdout is contaminated when outcomes influence model structure/parameters,
features, normalization, losses, thresholds, uncertainty, optimizer/controller
design, exclusions, acceptance criteria, or candidate selection beyond the
declared evaluation.

Relabel contaminated data `development` or `validation`, record why, withdraw
affected claims, and designate an untouched replacement before another final
claim. Data discussed to fix a failure is no longer a holdout.

Safety inspection may be necessary, but contaminates performance use unless it
reveals no relevant outcome information and that conclusion is independently
reviewed.

## 5. Synthetic data and domain randomization

Synthetic manifests record model revision, parameter distribution/correlations,
seeds, integration, action source, termination, and whether labels came from
optimization, replay, or another learned model. Ranges derive from evidence,
engineering bounds, or an explicit stress purpose—not a desired pass rate.

Report training, synthetic validation, physical validation, and physical holdout
separately. A policy trained on optimizer output identifies optimizer/model label
provenance and retains failed or unsolved scenarios. Domain randomization does not
convert model uncertainty into physical proof.

## 6. Storage, privacy, and retention

Large data stays outside Git or under ignored `results/` and `build/`. Git retains
hashes, compact manifests, schemas, small vectors, and reviewed summaries. Archive
identifiers must retrieve exact bytes or declare unavailability.

Never commit credentials, PII, protected material without authorization, caches,
environments, or personal absolute paths. Before deleting uniquely identifying
evidence, determine whether promoted configurations or claims depend on it and
prefer recoverable archival disposition.

## 7. Review and audit

Review checks hashes, split independence, acquisition grouping, calibration and
coordinates, derivation lineage, exclusions, privacy, and uses. Promotion confirms
that fit/development did not read holdout outcomes and scripts cannot silently
combine roles. Schema validity is necessary but reviewers must also determine
whether grouping truly prevents leakage and represents the claim.
