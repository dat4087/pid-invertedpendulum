# S005 — Integrated evaluation and next-platform decision

Status: `Planned`

Specification maturity: `Provisional outcome boundary`; define after S004.

Owner: Project owner

Program roadmap: [Physics-plus-residual modeling roadmap](../PHYSICS_PLUS_RESIDUAL_ROADMAP.md)

## Objective

Integrate reviewed S001–S004 evidence into a reproducible program-level decision.
Determine whether to continue residual modeling, collect targeted physical data,
revise the physics structure, adopt a Mac Studio compute stack, investigate native
export, or terminate an unproductive path.

## Entry gate

Required prior sprints must have independently reviewed dispositions and retrievable
artifacts. S005 may be narrowed or replaced when earlier evidence makes its current
hypothesis irrelevant.

S005 may integrate a partial or terminated path after `DataInsufficient`, a paused
S003, or a deliberately skipped S004. Each missing stage must have an independently
reviewed pause/termination disposition; absence of evidence cannot be presented as a
completed technical evaluation.

## Expected decision inputs

- contract and physical-data reproducibility from S001;
- regime qualification and data gaps from S002;
- scientific residual feasibility and failure analysis from S003;
- backend conformance, performance, capability, and maintenance evidence from S004;
- contradictions, unsupported claims, external artifact access, and unresolved
  safety/deployment boundaries.

## Provisional deliverables

- one-command reproduction of retained comparisons from declared artifacts;
- traceable evidence matrix mapping claims to reviewed records;
- infrastructure recommendation and rejected alternatives;
- explicit Blue export feasibility boundary, resource measurement plan, and parity
  requirements without deployment authorization;
- promotion records only for artifacts whose evidence supports a requested state;
- next experiment/sprint proposal or documented stop decision; and
- independent exact-candidate review.

## Allowed recommendations

S005 may recommend continued model development, targeted collection, physics-model
revision, compute-platform adoption, native inference feasibility work, or program
pause/termination. Completion is an evidence-backed decision, not a requirement to
promote a neural model or select Mojo/MAX.

## Update triggers

All workstreams, commands, performance gates, candidate identities, and promotion
requests remain intentionally undefined until S004 evidence exists. Defining them
now would create false precision and invite agents to optimize assumptions that may
not survive earlier sprints.
