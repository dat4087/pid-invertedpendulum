# Versioned experimental data

Large physical and derived artifacts in this tree are tracked by DVC, not ordinary
Git. See the [experimental data storage workflow](../docs/DATA_STORAGE_AND_DVC.md).

- `raw/`: immutable physical experiment bundles
- `external/`: retained source media or third-party evidence
- `derived/`: reproducible processed datasets with source lineage
- `manifests/`: small Git-tracked dataset definitions

Do not copy arbitrary working output from `results/` into this tree. Legacy files
must pass the S001 inventory, classification, validation, and independent review
before migration. No private DVC remote is configured yet.
