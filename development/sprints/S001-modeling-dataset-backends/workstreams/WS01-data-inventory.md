# S001.WS01 — Physical-data source inventory and custody boundary

Status: `Completed`

## Agent prompt

Create an exact, versioned inventory of every regular file below `results/`, then
select candidate physical evidence through the mechanical rules below. Record
hashes, sizes, formats, grouping, prior use, and access without interpreting model
performance or changing raw bytes. Do not call a local or merely named archive
reproducible unless a clean workspace successfully retrieves and hash-verifies it.

## Inputs and ownership

Inputs are local files below `results/`, existing readers and documentation, and the
dataset-custody policy. Freeze an inclusion-list hash before detailed inspection.
Own `config/datasets/source_inventory.yaml`,
`python/pidpendulum/data_inventory.py`, `tests/data/test_data_inventory.py`, and
`docs/data/LEGACY_DATA_INVENTORY.md`. Do not modify raw results or dataset schemas
owned by WS02.

## Mechanical selection boundary

1. Enumerate every regular file below `results/` in lexical relative-path order and
   record path, byte size, and SHA-256. Hash that complete enumeration.
2. A candidate physical record must be JSONL and contain the maintained hardware
   telemetry signature defined by this workstream's parser tests: timestamp/control
   tick, arm encoder/state, pendulum ADC/state, action/bridge mode, and runtime recipe
   or backend identity fields. Exact accepted aliases must be enumerated in code.
3. Retain the physical record plus adjacent manifest/configuration/calibration files
   explicitly referenced by it. Do not retain plots, Markdown, progress files,
   simulator-only outputs, or unreferenced analysis summaries as raw evidence.
4. Assign every non-retained file exactly one deterministic exclusion category:
   `simulated`, `derived`, `plot_or_media`, `progress`, `duplicate`, `incomplete`,
   `unsupported_format`, or `unknown`.
5. Hash the retained-source list separately. A rule change requires an amendment and
   regeneration of both hashes.

## Required inventory fields

For every included source record:

- repository-relative logical identity and anonymous source description;
- SHA-256, byte size, media/record format, and schema/reader identity;
- acquisition/run identity and related-record group;
- `split_role`: fit, development, validation, holdout, or unassigned;
- `inspection_state`: untouched, inspected, or contaminated;
- access state: `tracked`, `archived`, `unverified-archive`, `local-only`, or
  `unavailable`;
- archive identifier, retrieval command, retrieval-test date and verified hash, or
  explicit `none` and reason;
- calibration/configuration references when known; and
- permitted/prohibited uses, privacy, retention, and known quality limitations.

The committed inventory must contain no personal absolute path, account name, host
account, credential, or raw physical data.

## Verification and acceptance

Tests must reject duplicate logical/source identities, duplicate bytes presented as
independent groups, malformed hashes, missing access state, archive claims lacking a
successful retrieval/hash test, personal paths, and inspected evidence labeled
untouched.

Run from the repository root:

```sh
pixi run python -m pytest -q tests/data/test_data_inventory.py
pixi run check
```

Acceptance is binary: every included file has all required fields, inventory totals
match both frozen enumeration boundaries, and the workstream reports either that all
retained sources are reproducible or lists each unverified/local-only/unavailable
source.

## Handoff and nonclaims

Handoff includes the inventory, inclusion-list hash, commands, excluded-file list
with reasons, access disposition, and limitations. WS02 consumes only inventoried
sources. A complete inventory does not establish signal quality, independence,
representativeness, or fitness for learning.
