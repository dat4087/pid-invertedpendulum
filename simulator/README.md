# Simulator

The implemented Python package is `python/pidpendulum/simulator`. It provides a
deterministic reduced Furuta plant, quasi-static motor and bridge model,
quantized sensors, finite-difference estimator, `SimBackend`, fixed multirate
runner, safe smoke-test controllers, canonical logging/replay, and plots.
An isolated five-state acceleration/reversal analysis adds inductive motor
current without changing the default fast controller-development plant.

Run the committed smoke experiment from the repository root:

```sh
pixi run experiment --backend sim \
  --config config/experiments/sim_smoke.yaml \
  --output build/sim-smoke
```

The plant integrates at 4 kHz, sensors and control run at 200 Hz, canonical
telemetry records every control tick, and visualization samples at 50 Hz. The
experiment resolves `config/plant/initial_estimate.yaml`: geometry, pendulum
mass, COM, and inertia have documented measurement origins, while arm composite
inertia/friction and pendulum damping remain estimates. Simulation results must
not justify powered hardware authority until the remaining parameters and
uncertainties are characterized.

## Sinusoidal PWM frequency response

Run the committed small-signal sweep around downward rest with:

```sh
pixi run frequency-response \
  --config config/analysis/sinusoidal_pwm.yaml \
  --output build/sim-frequency-response
```

Each case starts from the same zero state. The simulator compares 0.5%, 1%, 2%,
and 5% peak signed DRIVE duty at 200 Hz, integrates at 4 kHz, discards 30
seconds, and then fits offset, arm drift, sine, and cosine terms. The 49-point
grid has 0.02 Hz spacing around the arm antiresonance and coupled pendulum
resonance. It writes CSV and JSON data plus `frequency_response.png` and
`sensor_observability.png`; existing output directories are never overwritten.

With the current estimated plant/motor profile, the arm antiresonance is near
1.53 Hz. Pendulum gain peaks at 2.04 Hz for 0.5--1% duty, 2.02 Hz for 2%, and
1.98 Hz for 5%. At their respective peaks, modeled current is approximately
9.2, 18.3, 36.7, and 91.6 mA. The 0.5% case yields about 17 ADC counts near
resonance but is marginal for the arm encoder over much of the band. A 1--2%
simulation stimulus provides better quantized-sensor observability while its
normalized response remains close to the 0.5% result. The 5% response shows
mild amplitude dependence and roughly 1% harmonic distortion near resonance.

These are describing-function results from an estimated, nonlinear model—not
predictions validated on the physical mechanism. Real hardware includes noise,
static friction, backlash, and PWM dead zones absent or provisional here, so its
excitation must be selected by a separately bounded characterization procedure.

## Acceleration and torque-reversal envelope

Run the simulation-only five-state envelope with:

```sh
pixi run reversal-envelope \
  --config config/reversal/acceleration_reversal.yaml \
  --output build/sim-reversal-envelope
```

Each case starts at downward rest, applies positive duty for 0.5 seconds, then
immediately applies equal negative duty for 0.5 seconds. The analysis compares
10%, 25%, 50%, 75%, and 100% duty across provisional 0.5, 1, and 2 mH winding
inductances. It writes a summary CSV, replayable JSON traces, and a current
plot. The fixed-voltage averaged-PWM model includes back-EMF and current
continuity but omits PWM ripple, source sag, thermal dynamics, and detailed
bridge recirculation.

Using the current parameter estimates, the 1 mH cases produce the following
current envelope:

| Duty | Start peak | Reversal peak | Whole-case RMS |
| ---: | ---: | ---: | ---: |
| 10% | 0.18 A | 0.30 A | 0.16 A |
| 25% | 0.45 A | 0.74 A | 0.40 A |
| 50% | 0.91 A | 1.46 A | 0.79 A |
| 75% | 1.36 A | 2.18 A | 1.18 A |
| 100% | 1.82 A | 2.85 A | 1.57 A |

The 50% and larger reversals exceed the Blue driver's approximately 1.2 A
average rating and the motor connector's approximate 1 A constraint, although
the simulated peaks remain below the driver's 3.2 A short-peak data-sheet
value. A peak rating alone does not establish an allowable pulse duration.
The simulated arm travels multiple radians in the aggressive cases. The real
mechanism permits unlimited rotations, but these high-speed trajectories remain
unrepresentative of controlled swing-up.
Motor constants, arm inertia, friction, inductance, driver loss, and source sag
remain insufficiently characterized for these numbers to authorize hardware.

## Simulation-only energy swing-up

Run the first no-balance energy-shaping evaluation with:

```sh
pixi run swing-up-evaluation \
  --config config/swingup/energy_sweep.yaml \
  --output build/sim-swing-up-evaluation
```

The controller estimates pendulum-only energy, switches pumping direction with
pendulum phase, centers the arm, limits duty and duty slew, and latches STANDBY
on capture eligibility or arm overspeed. It deliberately has no balance handoff.
The committed sweep compares 10--35% duty and three arm-centering gains for 20
virtual seconds from downward rest.

The current sensor model maps continuous mechanical rotation through a
provisional cyclic potentiometer with a 0.1 rad invalid gap centered at
`-pi/2`. Raw ADC validity clears in the gap; the estimator propagates from its
last measured rate for at most 50 ms and reconciles revolution count when valid
data returns. These assumptions are configurable and remain uncharacterized.

With this corrected sensor, no unlimited-rotation case reached the 15-degree,
3 rad/s capture window or target energy. With the corrected geometry, the best
energy case was 20% duty and arm gain 0.8 at 0.788 times target, approaching
within 1.66 rad of upright with 0.39 A peak quasi-static current. Increasing
duty did not improve the current policy. No nominal case exceeded
the 15 rad/s arm-speed abort threshold. Arm excursion remains telemetry, not a
safety boundary. Earlier results above target energy used the retired
single-branch sensor model and must not be used for controller conclusions.

Run the focused sensor sensitivity sweep with:

```sh
pixi run swing-up-evaluation \
  --config config/swingup/sensor_sensitivity.yaml \
  --output build/sim-swing-up-sensor-sensitivity
```

The 0.3 rad side gap caused the 20% case to exceed the 50 ms propagation bound
and latch safe output. With corrected geometry, provisional four-count noise
plus 10 ms periodic dropout changes the 25% case from 0.285 to 0.302 times target
energy; that small increase is trajectory sensitivity, not evidence that noise
helps. Moving the gap to upright made little difference because this controller
never approached upright closely enough. These are sensitivity results, not
sensor measurements.

The result shows that merely reaching target scalar energy is insufficient:
the present switching/centering policy does not place angle, angular rate, and
arm position in the capture region simultaneously. The next controller change
must improve phase and arm-motion management; raising duty is not justified by
this result.

Render any completed sweep case as a synchronized 3D/telemetry GIF. For the
current best upright approach:

```sh
pixi run swing-up-animation \
  --result build/sim-swing-up-cyclic-sensor/swing_up_evaluation.json \
  --output build/sim-swing-up-cyclic-sensor/swing_up_20pct_kp_0p8.gif \
  --duty 0.20 \
  --arm-position-gain 0.8 \
  --fps 10
```

The geometry uses the reduced model's 156 mm arm radius and the separately
recorded 135 mm pivot-to-end pendulum length. It is synchronized to truth
telemetry but is not a dimensionally complete CAD representation.
