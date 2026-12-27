# Repository instructions for coding agents

These instructions apply to the entire repository.

## Sources of truth and planned work

Adopted runtime/control behavior belongs in architecture documents; physical
procedures and measurements belong in the characterization plan; model, learning,
and compute direction belongs in the model-identification strategy. Generated
outputs and reports are views rather than independent authority.

Before multi-workstream, experimental, dataset, model, controller, or backend work,
read the applicable policies:

- `docs/development/WORK_PLANNING_POLICY.md`
- `docs/development/EXPERIMENT_GOVERNANCE_POLICY.md`
- `docs/development/DATASET_CUSTODY_AND_HOLDOUT_POLICY.md`
- `docs/development/MODEL_AND_CONTROLLER_PROMOTION_POLICY.md`

Delegated work uses a canonical sprint/workstream specification under
`development/sprints/`. Its `Agent prompt` is the durable delegation packet and
cannot override policy or grant hardware, external mutation, commit, push, or
publication authority. Preserve dataset splits and holdouts; do not inspect
holdout outcomes to guide development. Completed implementation is not promotion.

## Documentation is part of implementation

All new or modified source and test files must be thoroughly documented before
work is reported complete.

- Document every public class, structure, function, configuration field, and
  state transition.
- Explain safety assumptions, units, ownership, timing, reset behavior, and
  failure behavior wherever they affect correct use.
- Each test must explain the behavior it protects, why that behavior matters,
  and any non-obvious setup or assertion.
- Comments must explain intent and reasoning rather than merely restating the
  syntax of the following line.
- Internal helpers require documentation when their contract or purpose is not
  immediately obvious.
- Review comments whenever behavior changes; stale documentation is a defect.
- Run `pixi run check-docs` and `pixi run check` before reporting completion.

Documentation coverage checks enforce the presence of expected documentation,
but they cannot assess accuracy or usefulness. The final review must therefore
include a deliberate source-comment and docstring review.
