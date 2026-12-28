# Physics-plus-residual modeling roadmap

Status: program direction; later sprint detail is intentionally provisional.

## Program question

Can a physics model augmented by a learned residual improve prediction of measured
swing-up, capture, and upright-balance motion, and which Mac Studio infrastructure
best supports continued development without imposing a training stack on the
BeagleBone Blue runtime?

The end-to-end question remains visible while work proceeds through bounded
sprints. Evidence from each sprint refines the next; provisional later plans are
forecasts, not promises to preserve assumptions disproved earlier.

## Technical direction

The maintained physics model remains explicit. A learned residual may predict only
the remaining state-transition error from causally available state, action, voltage,
parameter, validity, and bounded-history inputs. This is physics-informed hybrid
learning, not necessarily a conventional PINN trained on equation residuals.

## Shared terms

| Term | Program meaning |
| --- | --- |
| Learned residual | Model predicting error left by a named physics revision rather than replacing it. |
| Prediction horizon | Elapsed time from input to evaluated state; planned evaluation includes one control step and exactly 20 intervals at 200 Hz (100 ms). |
| Backend | Implementation of the same declared rollout or learning operation on a software/compute path. |
| Conformance | Agreement with a reviewed reference within predeclared numeric and decision tolerances; not physical validation. |
| Promotion | Separate reviewed adoption decision; not implied by sprint completion. |
| Physical holdout | Related physical runs whose outcomes influenced no fitting, selection, thresholds, or decisions. Inspected runs cannot regain this status. |

## Sprint series

| Sprint | Outcome | Current detail | Entry dependency |
| --- | --- | --- | --- |
| [S001](S001-modeling-dataset-backends/README.md) | Reproducible contracts and interoperability smoke path | Fully specified | None |
| [S002](S002-physical-dataset-qualification/README.md) | Dataset suitability and experiment/holdout plan | Executable specification | S001 plus reproducible physical inputs |
| [S006](S006-calibration-motor-acquisition/README.md) | Calibration and motor/arm dataset foundation | Executable specification | S002 `DataInsufficient` disposition and reviewed acquisition plan |
| [S003](S003-residual-feasibility/README.md) | PyTorch physics-plus-residual feasibility | Provisional scientific protocol | S006 plus successor acquisitions produce reviewed qualified data or approved reduced scope |
| [S004](S004-compute-scaling/README.md) | CPU, PyTorch/MPS, and time-boxed Mojo/MAX comparison | Provisional benchmark boundary | S003 fixed model/workload |
| [S005](S005-integrated-decision/README.md) | Integrated recommendation and next-stage disposition | Outcome-level | Reviewed S001–S004 evidence |

## Decision flow

1. S001 freezes common contracts and states whether physical bytes are reproducible.
2. S002 returns `DatasetQualified`, `QualifiedForReducedRegimes`, or
   `DataInsufficient`. Insufficient data produces a reviewed collection plan and
   pauses S003 rather than encouraging synthetic substitution.
3. S006 executes the calibration and motor/arm fit-development foundation required
   by S002. Later acquisition work must still qualify attached dynamics and preserve
   validation/holdout custody before physical S003 claims begin.
4. S003 separates pipeline completion from scientific support. A negative result is
   retained evidence and does not trigger architecture search inside S003.
5. S004 compares compute paths only on the fixed S003 problem. Mojo/MAX is
   time-boxed and may be rejected without blocking the program.
6. S005 recommends continuation, targeted collection, model revision,
   infrastructure adoption, or termination.

## Cross-sprint invariants

- Dataset identity, grouping, splits, lineage, and prior use are versioned.
- Inspected data are never relabeled as untouched holdout.
- State order, units, timing, action meaning, and decisions use reviewed contracts.
- Scientific recipes and benchmark manifests freeze before outcomes are examined.
- Negative and unsupported results remain visible.
- Training infrastructure does not silently become a Blue dependency.
- Hardware, network mutation, installation, commit, push, and promotion require
  separate authority.

## Updating later sprints

At each completion, the integration owner proposes evidence-based amendments to the
next sprint. Amendments may narrow scope, change dependencies, replace hypotheses,
or pause the series, but preserve history. Only the next sprint's specification
maturity should change from `Provisional` to `Executable`; its lifecycle remains
`Planned` until prerequisites and authority permit transition to `Ready`.
