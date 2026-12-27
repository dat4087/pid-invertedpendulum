# S004 — Compute and framework scaling

Status: `Planned`

Specification maturity: `Provisional`; refine from the fixed S003 workload.

Owner: Project owner

Program roadmap: [Physics-plus-residual modeling roadmap](../PHYSICS_PLUS_RESIDUAL_ROADMAP.md)

## Objective

Compare serial Python, deterministic parallel CPU, PyTorch CPU/MPS, and a time-boxed
Mojo/MAX prototype using the same reviewed rollout, data preparation, residual
inference, combined prediction, and—where supported—training-kernel workloads.
Select no platform merely because of peak speed.

## Entry gate

S003 must provide a frozen contract, fixtures, exact model architecture/weights,
example manifests, precision classes, and scientific workload. S004 does not change
the learning problem or compensate for a negative S003 result by tuning it.

If S003 returns `PipelineValidNoImprovement`, S004 does not start automatically. Its
executable amendment must choose and justify one of two paths: benchmark only physics
rollouts/generic fixed kernels, or retain the unsuccessful residual as a deliberately
representative compute workload. It may not describe that residual as scientifically
supported.

## Provisional work areas

- deterministic CPU-parallel runner with stable IDs, seeds, order, and failure
  records across worker counts;
- PyTorch CPU/MPS conformance and capability measurement;
- Mojo/MAX environment probe and prototype isolated from maintained runtime code;
- predeclared benchmark manifests and tolerance derivation frozen before timing;
- cross-backend correctness, latency, throughput, memory, dependency, and
  maintenance comparison; and
- independent review of fairness, unsupported paths, and recommendations.

## Mojo/MAX exploration boundary

The executable S004 revision must name supported Modular versions, exact capability
probes, installation authority/status, and a wall-clock or task budget before work
begins. Valid dispositions are:

- `SupportedAndConforming`;
- `UnsupportedByNamedVersionOrProbe`;
- `BlockedByUnauthorizedInstallation`; or
- `RejectedForCostOrMaintenance`.

Mojo/MAX rejection does not block S004 if the prescribed probes and evidence are
complete.

## Benchmark requirements to freeze later

- named single and batch rollout scenarios;
- exact seeded parameter distributions and batch sizes;
- data-preparation, forward, backward, inference, and combined-prediction workloads;
- warm-up/repetition counts, timing percentiles, memory method, and host power state;
- precision/conformance classes and discrete-decision requirements; and
- artifact retrieval and one-command reproduction behavior.

## Expected disposition

S004 recommends retained compute paths with explicit evidence, rejects unsupported
paths visibly, and identifies whether Mojo/MAX adds enough value to justify continued
maintenance. It does not select a Blue runtime or validate physics.
