# Simulator

The implemented Python package is `python/pidpendulum/simulator`. It provides a
deterministic reduced Furuta plant, quasi-static motor and bridge model,
quantized sensors, finite-difference estimator, `SimBackend`, fixed multirate
runner, safe smoke-test controllers, canonical logging/replay, and plots.

Run the committed smoke experiment from the repository root:

```sh
pixi run experiment --backend sim \
  --config config/experiments/sim_smoke.yaml \
  --output build/sim-smoke
```

The plant integrates at 4 kHz, sensors and control run at 200 Hz, canonical
telemetry records every control tick, and visualization samples at 50 Hz. The
initial parameters are explicit engineering estimates, not characterized
properties of the physical mechanism. Simulation results must not be used to
justify powered hardware authority until those parameters are measured.
