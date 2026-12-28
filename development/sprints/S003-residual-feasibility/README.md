# S003 — Physics-plus-residual feasibility

Status: `Planned`

Specification maturity: `Provisional`; refine from S002 disposition.

Owner: Project owner

Program roadmap: [Physics-plus-residual modeling roadmap](../PHYSICS_PLUS_RESIDUAL_ROADMAP.md)

## Objective

Test whether one predeclared, small PyTorch learned residual improves the maintained
physics model's short-horizon prediction on qualified measured regimes. Separate
pipeline completion from scientific support and preserve negative results.

## Entry gate

S002 returned `DataInsufficient`, so physical S003 claims remain blocked. S006 and
its acquisition successors must produce reviewed calibration/parameter identities,
qualified fit/development and validation evidence, and sealed holdouts. A later
reviewed qualification may return `DatasetQualified` or
`QualifiedForReducedRegimes`; a reduced disposition narrows S003 before its
training recipe is frozen. Software-only pipeline work may use synthetic fixtures
but cannot satisfy this physical entry gate.

## Provisional work areas

1. Freeze the physics-plus-residual contract: causal features, target, state update,
   units, wrapping, one-step and exactly 20-step/100 ms evaluation, invalid input,
   uncertainty statement, and future native export boundary.
2. Freeze one exact architecture, optimizer, learning rate, seed list, stopping rule,
   normalization source, bootstrap method, primary metrics, and improvement rule
   before validation outcomes are examined.
3. Implement generic PyTorch tensor/CPU/MPS primitives with a clear boundary from
   the scientific training/evaluation pipeline.
4. Train on fit/development groups only and compare physics-only versus corrected
   prediction on identical validation examples.
5. Report swing-up, capture, and balance separately, limited to qualified regimes.
6. Independently review leakage controls, zero-residual equivalence, target parity,
   metrics, and claims.

## Planned scientific outcomes

| Outcome | Meaning |
| --- | --- |
| `ResidualSupported` | Predeclared primary improvement rule passes without disallowed regime regression. |
| `PipelineValidNoImprovement` | Reproducible pipeline passes, but scientific improvement rule does not. |
| `ResidualEvaluationBlocked` | Reviewed required input or contract is unavailable; no scientific claim is made. |

No outcome promotes a model to closed-loop or Blue use.

## Expected deliverables

- reviewed learned-residual contract and schema;
- fixed training/evaluation configuration and data hashes;
- PyTorch baseline, tests, seeds, artifact metadata, and retrieval policy;
- physics-only and corrected one-step/100 ms regime-specific metrics;
- confidence intervals, failure analysis, and independent review.

## Update triggers

Exact feature availability, qualified regimes, sample counts, split/group structure,
architecture size, metrics, thresholds, and artifact storage must be revised from
reviewed S006 and successor-acquisition evidence before workstreams are delegated.
