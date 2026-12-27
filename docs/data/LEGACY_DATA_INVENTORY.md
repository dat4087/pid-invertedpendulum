# Legacy experimental-data inventory

Status: S001.WS01 candidate; scientific suitability is not evaluated here.

## Selection boundary

The inventory generator enumerates and hashes every regular file below `results/`.
It then retains only unique JSONL content that exposes all of these groups within
the first 256 parsed records:

- control time or tick;
- arm encoder/state;
- pendulum ADC/state;
- requested or applied action/bridge mode; and
- Blue/runtime/recipe identity.

This strict signature selects control-learning telemetry without inferring meaning
from filenames. Sensor-only captures, progress files, plots, simulations, and
analysis summaries remain enumerated but are excluded from the retained source list.
Exclusion does not authorize deletion and does not mean a file lacks all future use.

## Custody interpretation

All retained legacy sources have:

- `split_role: unassigned`;
- `inspection_state: inspected`; and
- `access_state: archived` after the clean-workspace retrieval described below.

They cannot be used as untouched holdouts. The repository records the DVC pointer,
directory-object hash, retrieval-test date, and each source's verified SHA-256, but
does not commit the Mac-local remote path. S002—not WS01—will evaluate signal
quality, coverage, annotations, grouping, and scientific utility.

## Reproduction

From the repository root:

```sh
pixi run python python/pidpendulum/data_inventory.py
pixi run python -m pytest -q tests/data/test_data_inventory.py
```

The command writes `config/datasets/source_inventory.yaml`. Its complete-enumeration
hash covers relative path, size, and SHA-256 for every file. Its retained-source hash
covers the selected canonical relative paths and content hashes.

The raw payload is represented by
`data/raw/legacy-blue-control-telemetry-v1.dvc`. The configured local DVC remote is
intentionally machine-local and ignored by Git. On a configured Mac, reproduce the
archived bytes with:

```sh
pixi run dvc pull data/raw/legacy-blue-control-telemetry-v1.dvc
```

WS01 verified this operation in a newly initialized no-SCM DVC workspace and then
verified all 401 restored source hashes. `config/datasets/source_archive.yaml`
records the portable result without exposing a personal path.

Check whether the ignored machine-local remote is configured with:

```sh
pixi run dvc remote list
```

If `local-archive` is absent, create a writable storage directory outside the
repository and configure its path locally (replace the placeholder):

```sh
pixi run dvc remote add --local -d local-archive /path/to/local/dvc-storage
```

The `--local` setting writes only ignored `.dvc/config.local`; never put a personal
absolute path in tracked `.dvc/config` or documentation.

## Nonclaims

The inventory does not establish physical truth, data quality, independent sampling,
calibration validity, representativeness, or fitness for residual-model training.
