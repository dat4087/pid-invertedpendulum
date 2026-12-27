# Work Planning Policy

Status: active policy for coordinated development work.

This policy defines when work needs a sprint, how sprints are divided into
workstreams, where agent prompts live, and what completion means. It deliberately
omits timing ledgers, formal settlements, control registries, and review of routine
edits. Scientific evidence and promotion are governed by the related policies.

## Table of contents

- [1. Sources and precedence](#1-sources-and-precedence)
- [2. Choosing the planning level](#2-choosing-the-planning-level)
- [3. Sprint contract](#3-sprint-contract)
- [4. Workstream contract and agent prompt](#4-workstream-contract-and-agent-prompt)
- [5. Status and transitions](#5-status-and-transitions)
- [6. Parallel ownership and integration](#6-parallel-ownership-and-integration)
- [7. Scope changes and blockers](#7-scope-changes-and-blockers)
- [8. Review and completion](#8-review-and-completion)
- [9. Repository layout](#9-repository-layout)
- [10. Prohibited process inflation](#10-prohibited-process-inflation)

## 1. Sources and precedence

Repository instructions in `AGENTS.md` apply to every task. For planned work,
authority descends in this order:

1. the user's current request and explicit side-effect authority;
2. adopted architecture and safety constraints;
3. this and the applicable evidence, dataset, and promotion policies;
4. the sprint specification and frozen shared interfaces;
5. the individual workstream specification and agent prompt; and
6. implementation notes and generated reports.

A workstream cannot widen its sprint, override policy, authorize hardware,
commit, push, publish, or mutate an external system. Generated plans and reports
are views, not independent authority.

Related policies are the [Experiment Governance Policy](EXPERIMENT_GOVERNANCE_POLICY.md),
[Dataset Custody and Holdout Policy](DATASET_CUSTODY_AND_HOLDOUT_POLICY.md), and
[Model and Controller Promotion Policy](MODEL_AND_CONTROLLER_PROMOTION_POLICY.md).

## 2. Choosing the planning level

Use an ordinary task when a change is narrow, has one owner, introduces no new
scientific or public contract, and can be reviewed as one coherent diff. Examples
include a focused bug fix, documentation correction, behavior-preserving refactor,
or one additional unit test.

Use a sprint when work has any of these properties:

- two or more independently executable workstreams;
- a new dataset, model, controller, compute backend, or public contract;
- changes to scientific meaning, coordinates, safety, or deployment;
- shared interfaces that must be frozen before parallel implementation;
- separate implementation and integration gates; or
- promotion depends on evidence from several components.

Exploration does not require a sprint when outputs are clearly disposable and do
not alter maintained interfaces. Promotion of an exploratory result does require a
sprint or explicitly scoped candidate task.

## 3. Sprint contract

Each sprint has one permanent directory under `development/sprints/` and uses the
[sprint template](../templates/SPRINT_TEMPLATE.md). Its README is the canonical
human-readable plan. An optional `Sprint.yaml` may index workstream paths,
dependencies, statuses, and outputs, but does not duplicate detailed acceptance
text or agent prompts.

Before implementation, a sprint defines:

- identity, objective, user value, status, and owner;
- scope, non-goals, prerequisites, assumptions, and risks;
- authoritative inputs and shared interfaces;
- workstreams, dependencies, parallelism, owned paths, and integration points;
- final deliverables, verification commands, and quantitative gates;
- applicable evidence, dataset, promotion, hardware, and review policies; and
- separately authorized actions such as hardware, network, dependency installation,
  destructive changes, commit, push, or publication.

The sprint also defines specialized terminology needed for independent execution.
It distinguishes overloaded terms such as run, rollout, experiment, backend,
validation, and promotion. Exact paths or explicit inventory rules replace vague
references to "existing" inputs. Acceptance gates use measurable thresholds,
enumerated cases, or named decision procedures rather than subjective qualifiers.

A sprint records whether each action is currently authorized. The plan's statement
that an action will be needed is not authority to perform it.

Identifiers use `SNNN` in allocation order. Workstreams use `SNNN.WSNN`. Never
reuse or renumber an identity merely to make a list contiguous.

## 4. Workstream contract and agent prompt

An independently delegated workstream has one file under the sprint's
`workstreams/` directory and uses the
[workstream template](../templates/WORKSTREAM_TEMPLATE.md). Its `Agent prompt`
section is the canonical delegation packet. Chat may point to or narrow it, but is
not the only durable scope record.

Every workstream specifies its objective, prompt, prerequisites, authoritative
inputs, owned files, immutable interfaces, outputs, dependencies, constraints,
tests, acceptance criteria, non-goals, nonclaims, review, and handoff.

Verification sections contain commands executable from the repository root.
Acceptance criteria identify observable evidence and a binary pass condition.
Dependencies include the workstream that creates any schema, fixture, dataset, or
other artifact the workstream consumes; prose references do not replace dependency
edges.

An agent must be able to execute without reconstructing scope from conversation
history. The prompt says what must not change as well as what to build. If an
essential choice changes shared interfaces, scientific meaning, dataset custody,
or deployment scope, the agent stops and returns the choice to the sprint owner.

## 5. Status and transitions

| Status | Meaning |
| --- | --- |
| `Planned` | Scope exists but prerequisites or authority are incomplete. |
| `Ready` | Inputs, dependencies, interfaces, and authority are sufficient. |
| `InProgress` | Implementation or analysis is active. |
| `Blocked` | A named dependency, decision, evidence item, or authority is missing. |
| `Review` | Deliverables exist and required checks passed; review is pending. |
| `Completed` | Deliverables, checks, documentation, and integration passed. |
| `Rejected` | Evidence disproved the approach or the owner ended it. |

Status changes when reality changes. Blocked and rejected work preserves useful
outputs, failed assumptions, and reconsideration conditions. Completion does not
imply model or hardware promotion; promotion is a separate evidence state.

A multi-sprint roadmap may register later sprints as `Planned` while marking their
specification maturity `Provisional`. Such a sprint records only its objective,
entry evidence, expected dispositions, and update triggers. It is not independently
delegable and cannot transition to `Ready` until prior-sprint evidence has been used
to create complete workstream prompts, ownership, commands, and binary gates.

## 6. Parallel ownership and integration

Parallel workstreams have disjoint write ownership or an explicit shared-file
integration owner. Shared schemas, coordinates, test vectors, and backend contracts
are frozen before dependent implementation begins.

Each workstream names paths it may modify, interfaces it consumes but cannot
change, outputs downstream consumers use, and the integration owner. Independent
backends never modify the scalar reference merely to pass parity. A genuine defect
in a shared input returns to the sprint owner for coordinated amendment.

## 7. Scope changes and blockers

Changes inside the objective and frozen interfaces may be recorded locally. A
change to sprint outcome, scientific claim, dataset split, coordinates, public
schema, safety, dependency strategy, or hardware authority requires an amendment
before implementation. Record reason, affected workstreams, invalidated evidence,
new tests, and replay obligations. Materially different work gets a successor
sprint rather than a rewritten history.

## 8. Review and completion

Every workstream receives implementer self-review. Independent review is required
for freezing physical holdouts; accepting a model, backend, planner, learned policy,
or controller candidate; changing safety, coordinates, actuator, or deployment
behavior; promotion toward the Blue; or a sprint that explicitly requires it.

A reviewer may be a person or separately tasked agent that did not author the
candidate. Review examines the exact diff and artifacts, reruns checks, adds a
relevant adverse test for consequential candidates, and returns `Pass`,
`Correction required`, or `Reject` with evidence.

Completion requires all outputs, checks, documentation, contradictions, nonclaims,
and integration obligations to be settled. Commit and synchronization occur only
when authorized; they are not separate lifecycle states.

## 9. Repository layout

```text
development/sprints/
  README.md
  SNNN-short-name/
    README.md
    Sprint.yaml                 # optional index
    workstreams/
      WS01-short-name.md
```

Small sprints may keep workstreams in the sprint README. Separate files are
required for independent delegation, parallel work, or distinct ownership/gates.

## 10. Prohibited process inflation

This policy does not create mandatory timing ledgers, candidate seals, formal
settlements, control registries, review receipts, governance indexes, or independent
review for ordinary edits. A new permanent process artifact must identify a
recurring defect the existing policies and tests cannot address. Prefer a clearer
contract, narrower claim, or focused automated check.
