# S001.WS10 — PyTorch learned-residual feasibility baseline

Status: `Planned`

## Agent prompt

Train and evaluate a small PyTorch model implementing the WS09 learned-residual
contract. Its purpose is to test whether measured data support improvement over the
uncorrected physics model, not to optimize a production network or control hardware.
Keep architecture search deliberately limited and report negative results and
regime-specific regressions.

## Objective, inputs, and ownership

Depends on WS01, WS02, WS08, and WS09. Inputs are the frozen residual contract,
validated manifests/splits, dataset-suitability determination, scalar physics
reference, and named plant/configuration revisions. This workstream owns
`python/pidpendulum/learning/residual_baseline.py`,
`config/learning/residual_baseline.yaml`, `tests/learning/test_residual_baseline.py`,
versioned training metadata, and the S001 baseline report. Model weights and large
generated datasets remain outside Git and are addressed by hash and manifest.

## Implementation and evaluation constraints

- Use one predeclared multilayer perceptron baseline with no more than three hidden
  layers and 256 units per layer. Architecture changes require a recorded amendment;
  do not conduct an unreported hyperparameter search.
- Seed data loading, initialization, and training. Run at least three declared seeds
  and report all results rather than the best seed alone.
- Fit normalization and weights using only fit/development data. Validation data may
  compare declared candidates but may not update weights or normalization.
- Compare physics-only and physics-plus-residual predictions on identical examples
  at one-step and approximately 100 ms horizons.
- Report arm/pendulum angle and rate MAE and RMSE, multi-step drift, capture-state
  agreement, controller-decision agreement where observable, failure counts, training
  time, inference latency, memory, device, precision, and software versions.
- Report results separately for swing-up, capture, and balance. Aggregate improvement
  may not conceal a regression in one regime.
- If WS08 determines a regime is insufficient, mark its learning result unsupported;
  do not replace measured evidence with synthetic data without a sprint amendment.

## Acceptance, review, and handoff

The pipeline must reproduce the same split membership and training-example hashes
from the same inputs. A test must show that a forced zero residual exactly recovers
the physics-only prediction. The report must answer whether the residual improves
each declared metric/regime and include bootstrap confidence intervals across
related-record groups; no minimum improvement is required for an honest feasibility
result.

Run from the repository root:

```sh
pixi run python -m pytest -q tests/learning/test_residual_baseline.py
pixi run residual-baseline
pixi run check
```

Independent review is required before results support a follow-on modeling decision.
Handoff includes configuration, seeds, manifests/hashes, metrics, plots, failure
analysis, artifact metadata, commands, and limitations.

Nonclaim: baseline improvement does not qualify closed-loop use, establish causal
identification, or promote the learned model to the Blue.
