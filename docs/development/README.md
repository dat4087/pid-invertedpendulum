# Development policy index

These policies provide lightweight rigor for parallel modeling, computation, and
controller work:

- [Work Planning Policy](WORK_PLANNING_POLICY.md): sprint/workstream structure,
  canonical agent prompts, ownership, review, and completion.
- [Experiment Governance Policy](EXPERIMENT_GOVERNANCE_POLICY.md): experiment
  specifications, provenance, claims, reproducibility, and benchmark evidence.
- [Dataset Custody and Holdout Policy](DATASET_CUSTODY_AND_HOLDOUT_POLICY.md): raw
  evidence, split roles, derivation lineage, leakage, privacy, and retention.
- [Model and Controller Promotion Policy](MODEL_AND_CONTROLLER_PROMOTION_POLICY.md):
  evidence states and simulation, native, and hardware promotion gates.

The policies intentionally do not reproduce the heavier sprint settlement,
timing-ledger, or control-registry system used by larger projects. Reusable
templates are under [`docs/templates/`](../templates/), cross-backend numerical
meaning is under [`docs/contracts/`](../contracts/ROLLOUT_BACKEND_CONTRACT.md), and
durable decisions are indexed under [`docs/decisions/`](../decisions/README.md).

Operational templates include dataset manifests, experiment run records,
promotion records, and independent reviews. The first dogfood plan is
[`S001`](../../development/sprints/S001-modeling-dataset-backends/README.md).
