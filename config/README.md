# Configuration

Versioned plant, calibration, controller, safety, scenario, and experiment
profiles live here. Hardware measurements must include provenance, units,
uncertainty, and validity status. Simulation experiments name a plant profile;
the runner resolves its complete SI parameter set rather than silently using a
second configuration source. `plant/initial_estimate.yaml` mixes measured
GL-001 geometry and pendulum properties with clearly identified estimates.
`plant/restrained_decay_v1.yaml` preserves the same measured geometry but uses
the restrained free-decay inertia and explicit 0.00044 N m pendulum Coulomb
friction; the legacy profile explicitly keeps that term at zero.
`plant/capture_coast_inertia_candidate_v1.yaml` is a simulation-only effective
inertia candidate validated against direction-paired passive-coast holdouts. It
does not feed the deployed controller or generated LQR design.

`design_reports/upright_lqr_observer_characterized_v1.json` is the generated
200 Hz upright LQR/observer design for that profile. Its provenance records
that Coulomb friction remains in nonlinear evaluation but is omitted from the
local Jacobian so gain design is independent of friction-smoothing velocity.
The nominal hybrid and standalone swing-up configurations also select this
profile, keeping swing-up, capture, balance, and rendered mechanism geometry on
one characterized parameter source.
The hybrid configuration selects the simulation-first nonlinear model state
estimator. Its covariance assumptions are not yet hardware-calibrated and it is
not a substitute for the native estimator implementation required on Blue.
`hybrid_tuning/hybrid_tuning.yaml` defines the deterministic local search used to
replace the multi-revolution nominal swing-up with a motion-quality-ranked
capture. Generated tuning reports remain under ignored `build/` output.
The `hybrid-diagnostics` Pixi task compares stalled and capturing authority
cases while separating energy shaping, sensor validity, motor work, and
saturation; its generated traces and plot also remain under `build/`.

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

`detached_arm_model/identified_v1.yaml` records the lumped acceleration model
fit from the completed 130-pulse run. It remains separate from the full Furuta
`plant/` profile: without current or independently measured effective inertia,
duty gain and friction are identifiable only as acceleration ratios and cannot
be converted uniquely into physical torque parameters.

`detached_arm_model/identified_v2.yaml` preserves those DRIVE coefficients and
adds direction-specific COAST and BRAKE loss from the 72-run steady-decay
experiment. Its separate static-breakaway section records intermittent and
reliable duty observations without pretending rotor-position-dependent
stiction is one deterministic moving-friction coefficient. The v2 schema and
simulator map acceleration to generalized torque through the documented
reference inertia; current remains a separate provisional diagnostic.

`attached_pendulum_arm_model/identified_v1.yaml` records the corresponding
effective arm response with the pendulum attached near its hanging equilibrium.
It is useful for local prediction and comparison, but it is not a substitute
for the nonlinear coupled plant model used by swing-up and balance simulation.

`hybrid/hybrid_effective_v2.yaml` is the first accepted coupled candidate using
the v2 effective drive in nonlinear truth, estimator prediction, and LQR
design. The balance output adds direction-specific moving-Coulomb voltages
derived from the identified drive ratios. Its versioned
`balance_pendulum_rate_gain_scale` also mirrors the 1.15 multiplier deployed
after bidirectional physical handoff tests, so regenerated simulations use the
same capture gain vector. A physical A/B test rejected the initially proposed
0.85 steady multiplier after balance was lost at 9.5 seconds, so the maintained
profile retains 1.15 continuously. The scheduling fields remain available for
future bounded experiments. Configuration still does not itself authorize a
powered Blue run.

`motor_system_id/detached_arm_steady_decay.yaml` defines the follow-up compound
drive experiment. Its 12 unsigned conditions cross six duty levels with COAST
and BRAKE; both signs in three deterministic randomized blocks produce 72
runs. Every native daemon owns a five-second DRIVE plateau and a ten-second
terminal observation. Python renews the lease and waits for native completion,
but cannot extend either phase. Generate its immutable plan without hardware:

```sh
PYTHONPATH=python python -m pidpendulum.motor_system_id \
  --experiment config/motor_system_id/detached_arm_steady_decay.yaml \
  --plan-output build/detached-arm-steady-decay-plan.json
```

After copying a completed run to the Mac, validate and reduce its raw native
logs with:

```sh
pixi run steady-decay-analysis \
  --native-logs results/detached-arm-steady-decay-RUN_ID/native \
  --output results/detached-arm-steady-decay-RUN_ID/analysis
```

The analysis reconstructs speed from raw encoder counts rather than consuming
the runtime estimator's velocity. It writes per-trial CSV evidence, fitted
lumped COAST/BRAKE coefficients, a Markdown summary, and plots. Results remain
acceleration-domain ratios because the run contains no current measurement.

`arm_excitation/free_decay_v1.yaml` defines the simulation-only smooth
out-and-back arm trajectory, position-feedback bounds, return-settling gate,
and decay acquisition window. Its explicit deployment flag prevents treating
untuned feedback values as Blue motor authorization.

`arm_excitation_robustness/free_decay_v1.yaml` defines the deterministic,
balanced Mac sweep for that native controller. Run it with:

```sh
pixi run free-decay-robustness \
  --excitation config/arm_excitation/free_decay_v1.yaml \
  --robustness config/arm_excitation_robustness/free_decay_v1.yaml \
  --output results/free-decay-robustness-v1
```
