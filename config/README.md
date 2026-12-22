# Configuration

Versioned plant, calibration, controller, safety, scenario, and experiment
profiles live here. Hardware measurements must include provenance, units,
uncertainty, and validity status. Simulation experiments name a plant profile;
the runner resolves its complete SI parameter set rather than silently using a
second configuration source. `plant/initial_estimate.yaml` mixes measured
GL-001 geometry and pendulum properties with clearly identified estimates.

`analysis/sinusoidal_pwm.yaml` defines the deterministic stepped-sine PWM
sweep, including its frequencies, amplitude, integration/control rates,
discarded settling interval, and fitted observation window. Analysis profiles
describe host simulation only and do not authorize equivalent Blue experiments.
`reversal/acceleration_reversal.yaml` separately defines a five-state motor
current analysis for starts and rapid polarity reversals. Its unmeasured motor
inductance cases are sensitivity assumptions, not characterized parameters.
`swingup/energy_sweep.yaml` evaluates a simulation-only energy shaper without a
balance handoff across duty limits and arm-centering gains.
`swingup/sensor_sensitivity.yaml` repeats selected cases across provisional
potentiometer-gap and slip-ring assumptions pending physical characterization.

The `motor_characterization/` profiles are individually bounded Blue pulses;
connected execution additionally requires an exact native allowlist match.
Summarize completed native logs without conflating externally measured current:

```sh
python -m pidpendulum.motor_characterization_report \
  --log '+20%=results/positive20.jsonl' \
  --log=-20%=results/negative20.jsonl \
  --output results/motor-response.md
```

`motor_system_id/detached_arm_system_id.yaml` defines the reproducible
pendulum-detached contiguous experiment. It contains 13 unsigned
duty/duration conditions, five balanced repetitions, seed 4087, 5 s adaptive
settling, and 10 s block pauses. Both signs produce 130 total pulses. Generate
and inspect its immutable order without hardware using:

```sh
PYTHONPATH=python python -m pidpendulum.motor_system_id \
  --experiment config/motor_system_id/detached_arm_system_id.yaml \
  --plan-output build/detached-arm-system-id-plan.json
```
