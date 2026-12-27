# S002 — Physical dataset qualification

Status: `Planned`

Specification maturity: `Provisional`; refine after S001 review.

Owner: Project owner

Program roadmap: [Physics-plus-residual modeling roadmap](../PHYSICS_PLUS_RESIDUAL_ROADMAP.md)

## Objective

Determine, with predeclared criteria, whether reproducibly available physical data
support learned-residual development for swing-up, capture, and upright balance.
Produce a ranked experiment and untouched-holdout plan for missing evidence. Do not
train a neural model or collect hardware data in this sprint unless its specification
is later amended and separately authorized.

## Entry gate

S001 must pass independent review with `ReproduciblePhysicalInputs`. Dataset/run
schemas and the scalar rollout contract must be frozen. If S001 returns
`PhysicalInputsUnavailable`, S002 remains blocked while artifact custody is resolved.

## Provisional work areas

The executable revision is expected to define separate ownership for:

1. a suitability rubric frozen before aggregate outcomes are inspected;
2. deterministic annotation/segmentation for swing-up, capture, balance, invalid
   sensing, direction, action, voltage, and estimator-validity regions;
3. coverage/quality analysis by independent related-run group;
4. physical-versus-estimated/commanded signal provenance and observability limits;
5. future experiment, grouping, annotation, and untouched-holdout design; and
6. independent review of the exact suitability decision and plan.

## Criteria that must be frozen before execution

- required signals and calibration identities;
- minimum independent run groups and usable duration/windows per regime;
- direction, state, action, voltage, and sensor-validity coverage bins;
- maximum missingness/gap and timing uncertainty;
- related-record grouping and split rules;
- adjudicator and rule for borderline suitability; and
- exact report paths and commands.

## Allowed sprint dispositions

| Disposition | Meaning | Downstream consequence |
| --- | --- | --- |
| `DatasetQualified` | All predeclared regimes meet the reviewed rubric. | S003 may cover swing-up, capture, and balance. |
| `QualifiedForReducedRegimes` | Named regimes pass and others fail with evidence. | S003 requires explicit reduced scope; aggregate claims cannot include failed regimes. |
| `DataInsufficient` | No scientifically useful learning scope passes. | S003 pauses; reviewed data-collection plan becomes the next work. |

## Expected deliverables

- machine-readable suitability summary and immutable input manifest;
- separate regime coverage/quality reports and exclusions;
- annotation vocabulary and provenance;
- gap-ranked physical experiment matrix;
- proposed future holdout allocation that uses newly collected data only; and
- independent review record.

## Nonclaims and update triggers

Coverage does not prove identifiability, causal correctness, or model improvement.
S002 details must be updated from S001 source formats, access limitations, schema,
and review findings before any workstream becomes `Ready`.
