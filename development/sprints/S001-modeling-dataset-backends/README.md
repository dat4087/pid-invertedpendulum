# S001 — Reproducible model-learning foundations

Status: `Completed`

Owner: Project owner

Integration owner: `S001.WS05`

Program roadmap: [Physics-plus-residual modeling roadmap](../PHYSICS_PLUS_RESIDUAL_ROADMAP.md)

Applicable policies: all policies in `docs/development/`

Required independent review: physical-data inventory/custody boundary, dataset/run
schemas and scalar rollout reference through `S001.WS04`, then the final integrated
candidate through `S001.WS06`

## Authorization status

Planning, implementation, read-only inspection and hashing of `results/`, repository
writes required by WS01–WS06, and writes of approved data objects to the configured
Mac-local DVC remote are authorized. The intended disposition is locally
reproducible physical inputs using that remote. Hardware activity, external network
or cloud/archive mutation, destructive action, commit, push, and publication remain
separately authorized.

Local reproducibility must still be demonstrated by pulling exact objects into a
clean workspace and verifying their hashes. Failure to demonstrate that changes the
recorded disposition to `PhysicalInputsUnavailable`; it does not permit a weaker
reproducibility claim.

## Objective and user value

Establish the reproducible contracts and smallest end-to-end path that every later
physics-plus-residual sprint will use. A clean clone must validate a committed
scenario, execute the maintained non-batched Python simulator, and emit a validated
run record with deterministic reference outputs. Separately, inventory locally
available physical evidence by hash and access status so later sprints know what is
reproducible, unavailable, or contaminated by prior inspection.

S001 does not decide scientific data suitability, train a learned model, compare
accelerator frameworks, or operate the pendulum.

## Terminology

| Term | Meaning in S001 | Not to be confused with |
| --- | --- | --- |
| Scenario | Versioned initial state, parameters, actions, timing, and seed for one simulated trial. | The resulting execution. |
| Rollout | One simulated execution of a scenario over time. | Software deployment to the Blue. |
| Run | One tool invocation executing one or more rollouts and producing a run record. | One individual rollout. |
| Scalar Python reference | Maintained non-batched simulator defining expected model calculations. | Physical truth. |
| Reference fixture | Small committed input and expected output produced by the scalar reference. | An empirical measurement. |
| Source inventory | Versioned list of physical-data sources, hashes, access status, lineage, and permitted uses. | The physical bytes themselves. |
| Frozen | Independently reviewed and accepted for later use; changes require amendment and replay. | Permanently immutable. |
| Interoperability smoke test | Minimal scenario-to-rollout-to-run-record path proving contracts connect. | Scientific validation. |

Later terms, including learned residual, backend, conformance, and promotion, are
defined in the program roadmap and their owning sprint.

## Scope and non-goals

In scope:

- exact inventory of locally available physical logs and reproducibility status;
- dataset-manifest and experiment-run schemas and validation;
- truthful adapter for inventoried formats without changing raw bytes;
- scalar rollout input/output contract, fixtures, and tolerances;
- one committed, hardware-free interoperability smoke path; and
- independent review of every foundation consumed by S002–S005.

Non-goals:

- dataset-suitability conclusions or new physical experiments;
- creating an untouched physical holdout;
- physical-model fitting or equation changes;
- PyTorch, Mojo/MAX, neural training, parallel execution, or benchmarking;
- controller/runtime changes, deployment, or promotion.

## Authoritative inputs and data boundary

- [`docs/MODEL_IDENTIFICATION_AND_LEARNING_PLAN.md`](../../../docs/MODEL_IDENTIFICATION_AND_LEARNING_PLAN.md)
- [`docs/contracts/ROLLOUT_BACKEND_CONTRACT.md`](../../../docs/contracts/ROLLOUT_BACKEND_CONTRACT.md)
- all policies under [`docs/development/`](../../../docs/development/)
- maintained simulator code under `python/pidpendulum/`
- committed configuration referenced by the smoke scenario
- local files below `results/`, which are not assumed tracked, archived, remotely
  accessible, or suitable for learning

WS01 first enumerates every regular file below `results/`, then mechanically retains
candidate physical evidence using predeclared path/format rules and a named
hardware-record signature. Both enumeration and retained-list hashes are frozen
before WS02 adapts logs. Each retained source receives a hash, size, format, access
state, actual split role, and separate inspection state. If exact bytes cannot be
successfully retrieved into a clean workspace and hash-verified, the source is
`local-only`, `unverified-archive`, or `unavailable`; S001 cannot claim physical-data
reproducibility.

Inspected runs are fit/development/validation evidence, never untouched holdouts.
S001 may finish with `PhysicalInputsUnavailable`; that blocks S002 physical analysis
but not the committed simulator smoke path.

## Shared invariants

- Canonical state order and SI units from the rollout contract
- Continuous positions; wrapping only explicit error copies
- Explicit timing, voltage, bridge mode, integration step, and classifications
- Scalar IEEE-754 binary64 authority for S001 fixtures
- Deterministic scenario identity, seeds, and output ordering
- Raw physical bytes remain unchanged
- No inspected data may be relabeled as an untouched holdout

## Workstreams and dependency order

| ID | Purpose | Depends on | Status |
| --- | --- | --- | --- |
| `S001.WS01` | Physical-data source inventory and custody boundary | None | Completed |
| `S001.WS02` | Dataset/run schemas and inventoried-log adapter | WS01 | Completed |
| `S001.WS03` | Scalar rollout contract and deterministic fixtures | None | Completed |
| `S001.WS04` | Independent contract/custody freeze review | WS01–WS03 | Completed |
| `S001.WS05` | Contract integration and interoperability smoke path | WS02–WS04 | Completed |
| `S001.WS06` | Independent final integration review and disposition | WS05 | Completed |

WS01 and WS03 may run in parallel. WS02 waits for the inventory boundary. WS04
freezes custody, schemas, fixtures, and tolerances before WS05 integration begins.
WS05 alone owns shared Pixi integration and cannot redefine frozen artifacts. WS06
reviews the integrated candidate. Nothing is available to a later sprint until WS06
passes.

## Deliverables

- `config/datasets/source_inventory.yaml` with source hashes and access states
- validated dataset-manifest and experiment-run schemas
- adapter and manifest for every included source format
- scalar reference fixtures no larger than 5 MiB total
- named numerical and decision tolerances
- committed hardware-free smoke scenario and one-command execution
- validated run record and deterministic reference comparison
- intermediate review freezing custody/contracts before integration
- final independent review covering clean-clone reproduction and readiness

## Binary completion and disposition gates

| Gate | Required evidence | Pass condition |
| --- | --- | --- |
| Inventory | Inventory and validator | Every included source has hash, size, format, access state, prior-use role, and stable identifier or explicit absence |
| Custody | Manifest and negative tests | No duplicate group split, personal path, unresolved derivation, or inspected data labeled untouched holdout |
| Reference | Generator, fixtures, mutation tests | Two regenerations have identical hashes; state-order, sign, timing, omitted-term, and terminal-decision mutations each fail their named test |
| Contract | Schema and contract tests | Valid measured/simulated examples pass; wrong units, shapes, timing, hashes, roles, and invalid numerics fail |
| Smoke | Documented command and run record | Clean-clone hardware-free execution validates input, runs the scalar simulator, validates output, and matches frozen tolerances |
| Contract freeze | Intermediate review record | Reviewer independent of WS01–WS03 returns `Pass` before integration begins |
| Final review | Final review record | Reviewer independent of WS01–WS05 returns `Pass`; blocking correction requires successor review |

S001 records exactly one physical-input disposition:

- `ReproduciblePhysicalInputs`: every retained source has an identifier and retrieval
  procedure that has successfully reproduced and hash-verified exact bytes in a
  clean workspace; or
- `PhysicalInputsUnavailable`: local-only, unverified-archive, or unavailable
  sources and consequences are listed. This honestly completes S001 but blocks S002
  physical analysis.

All focused commands and `pixi run check` must pass. An unresolved blocker prevents
completion.

## Risks and nonclaims

- Contract parity does not establish physical accuracy.
- A complete inventory does not establish dataset suitability.
- Local files are not reproducible merely because hashes can be calculated.
- S001 does not authorize or create a physical holdout.
- The smoke path does not select a training or compute framework.

## Scope amendments

None. Append amendments with affected contracts, invalidated evidence, and replay
obligations; do not silently expand S001 into later stages.

## Completion summary

Completed with disposition `ReproduciblePhysicalInputs`. The exact 401-source
physical boundary is stored by DVC pointer and was restored into clean workspaces
with every source hash verified. All legacy sources remain inspected, unassigned,
and ineligible for an untouched-holdout claim.

The frozen scalar reference, dataset/run contracts, and hardware-free smoke path
passed independent foundation and final reviews. The final reviewed implementation
commit is `b63415f5a56e0a3c99ac4a875564c6b96a8fd949`. A fresh Git archive installed
offline, produced equal deterministic records across two smoke runs, rejected all
seven frozen-input substitutions, and passed 336 Python, 17 native, and 50 runtime
integration tests; 7 tests were skipped.

S001 establishes reproducible foundations and interoperability only. Dataset
suitability, physical-model accuracy, learned residual feasibility, accelerated
backend selection, and controller promotion remain later-sprint decisions.
