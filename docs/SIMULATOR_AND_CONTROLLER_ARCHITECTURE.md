# Rotary Inverted Pendulum Simulator and Controller Architecture

Status: active architecture. Initial geometry and pendulum properties have now
been measured; motor, arm-composite, friction, and safety-limit characterization
remain incomplete. This document deliberately separates measurements from
estimates and proposed implementation.

Measurement procedures, current status, uncertainty, and required result
artifacts are maintained in the authoritative
[characterization plan](CHARACTERIZATION_PLAN.md).
The validation, system-identification, offline-compute, predictive-control, and
optional learned-model strategy is maintained in the
[model identification and learning plan](MODEL_IDENTIFICATION_AND_LEARNING_PLAN.md).

## Table of contents

1. [Purpose and design goals](#1-purpose-and-design-goals)
2. [Confirmed system facts and open parameters](#2-confirmed-system-facts-and-open-parameters)
3. [Overall architecture](#3-overall-architecture)
4. [Common contracts and coordinate conventions](#4-common-contracts-and-coordinate-conventions)
5. [Simulator design](#5-simulator-design)
6. [Motor, driver, and supply model](#6-motor-driver-and-supply-model)
7. [Mechanical dynamics](#7-mechanical-dynamics)
8. [Added pendulum mass model](#8-added-pendulum-mass-model)
9. [Sensor and I/O emulation](#9-sensor-and-io-emulation)
10. [Controller software architecture](#10-controller-software-architecture)
11. [Simulation/hardware interoperability](#11-simulationhardware-interoperability)
12. [Logging, replay, and visualization](#12-logging-replay-and-visualization)
13. [BeagleBone Blue hardware configuration](#13-beaglebone-blue-hardware-configuration)
14. [Cable and adapter design](#14-cable-and-adapter-design)
15. [Existing STM32 control implementation](#15-existing-stm32-control-implementation)
16. [Translation from STM32 to BeagleBone Blue](#16-translation-from-stm32-to-beaglebone-blue)
17. [Control algorithms to implement and compare](#17-control-algorithms-to-implement-and-compare)
18. [Configuration and proposed repository layout](#18-configuration-and-proposed-repository-layout)
19. [Verification plan](#19-verification-plan)
20. [Safety requirements](#20-safety-requirements)
21. [External references](#21-external-references)

## 1. Purpose and design goals

The project will support the same controller logic in four modes:

1. deterministic Python simulation;
2. simulation with the eventual native C/C++ controller;
3. replay of recorded simulation or hardware observations; and
4. real-time execution on a BeagleBone Blue.

The simulator is not merely an animation. It must represent the coupled Furuta
pendulum dynamics, the motor electrical and mechanical behavior, the motor
driver and supply limits, sensor quantization and noise, sample timing, and
actuator delay. Its primary use is safe controller development and system
identification, not photorealistic rendering.

The design goals are:

- use SI units inside every model and controller;
- give simulation and hardware the same raw-sample, estimated-state, and action
  contracts;
- make the physical parameters explicit and versioned;
- permit deterministic, faster-than-real-time tests;
- reproduce sampling, quantization, delay, saturation, and faults;
- keep hardware access outside the control laws;
- start in Python, then migrate only timing-critical or safety-critical pieces;
- never require Python in the final real-time feedback loop; and
- treat simulated gains as initial candidates, not as authorization to energize
  uncharacterized hardware.

## 2. Confirmed system facts and open parameters

### 2.1 Confirmed or strongly supported facts

| Item | Current value | Basis |
| --- | ---: | --- |
| Motor family | MG513P20/MG513P2012V, 12 V nominal, 20:1 reduction | S2ins family listing and published MG513P20 table; exact installed suffix still requires confirmation |
| No-load output speed | approximately 549 RPM, reported tolerance about +/-40 RPM | S2ins MG513 family listing and published MG513P20 table |
| Rated output speed | approximately 439 RPM, reported tolerance about +/-32 RPM | Published MG513P20 table |
| Rated current | approximately 0.36 A | S2ins MG513 family listing and published MG513P20 table |
| Rated output torque | approximately 0.66 kgf cm = 0.0647 N m | S2ins MG513 family listing and published MG513P20 table |
| Stall current at 12 V | approximately 3.2 A | S2ins MG513 family listing and published MG513P20 table; do not verify with a prolonged stall |
| Stall output torque | approximately 3.8 kgf cm = 0.373 N m | S2ins MG513 family listing and published MG513P20 table |
| Nominal mechanical power | approximately 4 W | Published MG513P20 table |
| Encoder resolution | likely 260 pulses/channel/output revolution, or 1040 quadrature edges | S2ins listing; consistent with the original firmware's 13 x 4 x 20 calculation |
| Installed arm encoder calibration | 1080 quadrature counts/output revolution | Accepted 10-revolution measurement through Blue E1/eQEP0; rounded working value |
| Installed M1 motor polarity $s_m$ | -1 relative to the calibrated encoder sign | Raw +15% produced -35 counts and raw -15% produced +18 counts in matched 250 ms pulses; asymmetry remains to characterize |
| Detached-arm lumped drive gain | +14.115 / -15.043 rad/s^2 per volt-duty | 130-pulse, five-block Blue identification; current was not measured, so gain is an acceleration ratio rather than physical torque per volt |
| Detached-arm fit validation | 20.27 count holdout RMSE; 18.11 count all-data RMSE | Randomized block 5 held out; prior ideal reduction yielded 460.27 count holdout RMSE |
| Original motor driver | TB6612FNG channel B | STM32 pin mapping and original lower-board information |
| Original control interval | 5 ms (200 Hz) | TIM1 configuration and control callback |
| Original PWM | 10 kHz, period count 7200 | TIM3 configuration |
| Motor encoder scale assumed by firmware | 13 edges/rev, quadrature x4, 20:1 gearbox = 1040 counts/output rev | Comment in `control.c` |
| Pendulum sensor | WDD35D4-5K potentiometer | Root README |
| Installed pendulum ADC fit | count = 3926.5 - 11.7889 angle_deg over the valid branch | Four cardinal measurements on Blue AI0 after mechanical indexing |
| Installed pendulum dead zone | 12.639 degrees wide, centered 20.613 degrees before downward | Floating-wiper behavior and four-point fit |
| Arm and pendulum rotation | Unlimited complete rotations and reversals; pendulum analog signal uses a slip ring | Direct inspection of the installed mechanism |
| STM32 pendulum ADC | 12-bit, 0 to 3.3 V | STM32F103 and firmware configuration |
| BeagleBone pendulum ADC | 12-bit, 0 to 1.8 V | BeagleBone Blue ADC interface |
| BeagleBone motor rail | 2S battery rail, normally 6 to 8.4 V | BeagleBone Blue documentation and schematic |
| BeagleBone motor driver | TB6612FNG; about 1.2 A average and 3.2 A short peak per channel | BeagleBone Blue documentation |
| BeagleBone motor connector | approximately 1 A rating | BeagleBone Blue documentation |

### 2.2 Parameters that must not be guessed permanently

The simulator configuration must initially mark these fields as `estimated`
and later record the measurement method, date, uncertainty, and hardware serial
or configuration identifier:

- horizontal arm length, mass, center of mass, and inertia;
- pendulum rod length, mass, center of mass, and inertia;
- added-mass value, shape, and distance from the pendulum pivot;
- motor armature resistance and inductance;
- motor torque constant and back-EMF constant;
- gearbox ratio, efficiency, backlash, and reflected inertia;
- base-bearing and pendulum-bearing viscous/Coulomb friction;
- motor-driver voltage drop and effective resistance;
- battery open-circuit voltage and source resistance;
- encoder scale uncertainty and repeatability under powered operation;
- potentiometer electrical travel, offset, direction, noise, and linearity;
- ADC sample latency and effective noise;
- maximum safe angular speed/acceleration, motor current, and temperature; and
- BeagleBone control-loop timing distribution under the selected OS image.

The estimate `R_m ~= 12 V / 3.2 A = 3.75 ohm` is useful as an initial
armature-resistance prior, but it is not a substitute for measurement. At
8.4 V that estimate predicts about 2.24 A at stall, still above the Blue motor
connector rating and continuous driver rating.

The 549 RPM output speed and 20:1 reduction imply a motor-shaft no-load speed
of approximately 1,150 rad/s. Neglecting the unknown no-load current gives

$$
K_e \approx \frac{12}{1150}=0.0104\ \mathrm{V\,s/rad}.
$$

The rated output torque and current give the combined gearbox-efficiency and
torque-constant estimate

$$
\eta K_t \approx \frac{0.0647}{20(0.36)}
=0.0090\ \mathrm{N\,m/A}.
$$

### 2.3 Current GL-001 geometry and pendulum estimates

The supplied one-page `Robot Kit User Manual` identifies the mechanism as a
GoLingLing GL-001 and contains a dimensioned three-view drawing. It reports a
156 mm base-axis-to-pendulum-plane arm radius, 135 mm pendulum pivot-to-end
length, 189.5 mm overall horizontal envelope, 297 mm upright height, and 63 mm
base width. Direct inspection measured both ferromagnetic plates as 36 mm wide
and 3 mm thick. The drawing dimensions are seller documentation and have no
published tolerance; critical dimensions should eventually be checked with
calipers on the local unit.

Subsequent direct measurements of the assembled device give a 155 mm arm
radius, 135 mm pendulum pivot-to-end radius, and 170 mm base-to-arm-axis vertical
support. The first two agree with the drawing to the available measurement
precision; the versioned plant uses the drawing's 156 mm arm value for a stable
canonical input. The earlier 135 mm arm/156 mm pendulum interpretation was a
transposition and is invalid. The plant linearization, LQR, observer, swing-up,
and acceptance evidence must therefore be generated from the corrected profile.

The complete removable pendulum assembly weighed 154 g. A knife-edge balance
test located its COM at `65.0 +/- 0.5 mm` from the pivot. The remainder of the
assembly weighed 576 g, giving a 730 g total, but that remainder is not a usable
arm dynamic mass: it combines the stationary base and motor casing with the
rotating arm, hub, potentiometer body, rotor/gears, and hardware.

A 41.002 s, 30 fps free-decay video was analyzed by tracking the fixed pivot
screw pattern and the two holes in the pendulum plate. A damped-sinusoid fit to
the lower-amplitude portion gave approximately 1.534 Hz, or a 0.652 s period.
The earlier large-angle motion was slower, explaining a manual estimate near
0.8 s; that nonlinear large-angle period must not be used in the small-angle
inertia equation. With `m_p = 0.154 kg`, `l_p = 0.065 m`, and standard gravity,

$$
J_p = m_p g l_p\left(\frac{T}{2\pi}\right)^2
    \approx 1.06\times10^{-3}\ \mathrm{kg\,m^2}.
$$

The same hand-held recording produced a preliminary viscous damping estimate
of approximately `1.7e-4 N m s/rad`. That value has lower confidence because
base motion, perspective, dry friction, and amplitude-dependent period violate
the ideal fixed-pivot viscous model. Repeat the decay with the base rigidly
mounted before treating damping as characterized.

The simulator's `1.073e-3 kg m^2` arm inertia is a lower-bound calculation for a
uniform 156 x 36 x 3 mm steel plate using `7850 kg/m^3`. Ferromagnetism supports
but does not prove that material/density assumption, and the calculation omits
the hub, pendulum-angle sensor body, mounting hardware, and reflected drivetrain
inertia. The retained `0.002 N m s/rad` arm damping is still an engineering
placeholder. These limitations are encoded by the plant profile's `estimated`
status and must be covered by parameter sweeps.

The simulator now uses the installed-motor nominal midpoint `Rm = 3.95 ohm`
from repeated 3.7--4.2 ohm commutator-position measurements and
`Ke = Kt = 0.0107` in SI units from the arm-installed,
pendulum-removed voltage/current/speed series recorded in the repository
README. Equality of `Ke` and `Kt` remains an ideal-motor assumption;
gearbox efficiency/loss is not yet modeled. No-load current, winding
temperature, driver drop, and source sag make the estimates uncertain. The
former family-derived `Rm = 3.75 ohm`, `Ke = Kt = 0.0104` priors are retained
above only as provenance; the older `Ke = Kt = 0.030` values had no source and
are retired.

## 3. Overall architecture

```text
                       experiment configuration
                     (YAML, SI units, versioned)
                                  |
                                  v
  +-------------------- Experiment runner / supervisor --------------------+
  | modes: sim-python | sim-native | replay | hardware                    |
  +-----------------------------+------------------------------------------+
                                |
             RawSample / EstimatedState / Action contracts
                                |
             +------------------+------------------+
             |                                     |
             v                                     v
  +----------------------+              +-----------------------+
  | Controller           |              | Runtime backend       |
  | - estimator          |              |                       |
  | - state machine      |              | SimBackend            |
  | - swing-up/balance   |              |  - plant              |
  | - safety supervisor  |              |  - motor/driver       |
  +----------------------+              |  - sensor emulation   |
             |                          |                       |
             | signed duty command      | HardwareBackend       |
             +------------------------->|  - librobotcontrol    |
                                        |  - ADC/eQEP/PWM       |
                                        +-----------+-----------+
                                                    |
                                                    v
                                      common telemetry/log stream
```

The controller never calls `librobotcontrol`, SciPy, a plotter, or a simulator
directly. A backend produces a `RawSample`; the common input pipeline produces
an `EstimatedState`; and the backend accepts an `Action`. This is the principal
seam that permits simulation and hardware to be exchanged.

## 4. Common contracts and coordinate conventions

### 4.1 Coordinates

Use these conventions everywhere, including logs:

- $\theta$: horizontal driven-arm angle in radians, positive by the right-hand
  rule about the fixed $+z$ vertical axis;
- $\alpha$: pendulum angle in radians, with $\alpha=0$ vertically downward and
  $\alpha=\pi$ upright;
- $\dot\theta$, $\dot\alpha$: corresponding angular velocities;
- $i$: motor armature current, positive when it produces positive arm torque;
- $d$: signed PWM duty request in $[-1,1]$; and
- $V_a$: average motor armature voltage.

Angles used for error calculations must use a shortest-distance wrap function,
but the estimator and log should also retain continuous, unwrapped angles.
Encoder polarity $s_\theta$, potentiometer polarity $s_\alpha$, and motor
polarity $s_m$ are separate calibration values. A bring-up assertion requires
positive duty to produce positive initial $\ddot\theta$ after those mappings
are applied. A frame drawing shall be added once the physical arm orientation
and connector views have been photographed.

For the installed M1 wiring, characterization measured $s_m=-1$: positive raw
M1 duty moves in the negative calibrated encoder direction. Hardware command
mapping must therefore multiply controller duty by -1 unless the motor leads
are physically reversed. The simulator's controller-facing convention remains
positive duty/torque producing positive $\theta$; the hardware polarity is a
boundary calibration, not a change to the plant coordinate system.
With `motor_polarity: -1` enabled, a controller-facing +15% command for 250 ms
moved the encoder from -17 to +17 counts (about +11.3 degrees) at an initial
8.25 V battery reading, confirming the mapped convention end to end.

### 4.2 Raw sample and estimated-state contracts

Acquisition produces a raw sample containing only values that came from I/O:

```text
RawSample
  acquisition_time_ns: uint64
  sequence:            uint64
  pendulum_adc_raw:    int32
  arm_encoder_count:   int64
  battery_voltage_v:   float64
  acquisition_flags:   uint32
```

The calibration and estimator pipeline is the sole owner of derived state:

```text
EstimatedState
  sample:                RawSample
  arm_angle_rad:         float64
  pendulum_angle_rad:    float64
  arm_angle_unwrapped_rad:float64
  pendulum_angle_unwrapped_rad:float64
  arm_rate_rad_s:        float64
  pendulum_rate_rad_s:   float64
  estimator_flags:       uint32
  calibration_hash:      uint64
  estimator_hash:        uint64
```

The control law consumes only `EstimatedState`; it cannot choose between raw
and derived values. Raw samples are always retained so calibration and
estimation can be rerun. A dedicated STM32-compatibility adapter may consume
raw counts, but it must expose an `EstimatedState` with an explicit compatibility
version rather than bypassing the pipeline silently.

### 4.3 Action contract

```text
Action
  signed_duty:       float64       # clamp to [-1, 1]
  bridge_mode:       DRIVE | COAST | BRAKE | STANDBY
  controller_state:  DISARMED | CHARACTERIZE | SWING_UP | CAPTURE | BALANCE | FAULT
  reason:            uint32
```

`signed_duty` is the portable controller output. The simulation converts it to
average motor voltage; the hardware backend passes it to the Blue motor API.
Torque is a plant result, not the controller interface.

### 4.4 Step interface

The first Python controller interface should be deliberately small:

```python
class Controller(Protocol):
    def reset(self, config: ControllerConfig) -> None: ...
    def step(self, state: EstimatedState, dt_s: float) -> Action: ...
```

The native interface should use fixed-layout C structs with the same fields:

```c
void controller_reset(controller_t*, const controller_config_t*);
action_t controller_step(controller_t*, const estimated_state_t*, double dt_s);
```

No wall-clock calls, allocation, logging, or hardware access are allowed inside
`controller_step`.

## 5. Simulator design

### 5.1 Recommended numerical stack

Initial mandatory dependencies:

- NumPy for state and parameter arrays;
- SciPy for integration, optimization, and parameter fitting;
- `python-control` for linearization checks, controllability, LQR, and frequency
  response; and
- Matplotlib for plots and the first animation.

Optional later dependencies:

- SymPy for an independently generated symbolic dynamics oracle;
- CasADi for nonlinear MPC or automatic Jacobians; and
- PyArrow/Parquet for long experiment logs.

Do not make a third-party Furuta repository a runtime dependency. Reimplement
the equations behind this project's contracts and tests. Useful references are
listed in [External references](#21-external-references).

### 5.2 State and rates

The complete continuous plant state is

$$
\mathbf{x} = [\theta,\ \alpha,\ \dot\theta,\ \dot\alpha,\ i]^T.
$$

The fifth current state may be replaced by a quasi-static current calculation
when testing the reduced motor model. Both variants must share the same public
plant interface.

Use at least three time scales:

- integration step: initially $0.05$ to $0.25$ ms for the full electrical
  model, verified by convergence tests;
- sensor/control step: initially 5 ms (200 Hz); and
- logging/visualization: log every control step, render at 30 to 60 Hz.

PWM switching is intentionally not simulated. Duty is held for one controller
interval and converted to an average armature voltage. Integration continues
at the smaller plant step.

If the measured electrical time constant $L_m/R_m$ makes the equations stiff,
use `solve_ivp(..., method="Radau")`, or use the quasi-static current model for
controller iteration while retaining the full model as a validation case.

### 5.3 Determinism and scenarios

Every run records:

- configuration hash and Git commit;
- random seed;
- solver, tolerances, and step sizes;
- controller implementation and version;
- initial state; and
- injected disturbances/faults.

Scenario files should cover downward rest, near-upright capture, impulses,
added masses, parameter uncertainty, sensor noise, voltage sag, delayed samples,
missed deadlines, ADC disconnection, and encoder sign/count errors.

### 5.4 Simulation assertions

Automated tests must check:

- dimensions and units of all parameters;
- zero-input energy conservation when friction and electrical loss are disabled;
- energy monotonically decreases in an unpowered system with friction enabled;
- equal and opposite coupling between arm and pendulum;
- static pendulum acceleration has the correct sign;
- motor stall current, no-load speed, and back-EMF relationships;
- convergence when the integration step is halved;
- sensor quantization boundaries and angle wrapping; and
- identical controller outputs in direct and replay modes.

### 5.5 Disturbance and response scenarios

Disturbances are first-class, scheduled simulation inputs. They are separate
from controller actions and from sensor/actuator faults, and the controller does
not receive advance knowledge of their schedule.

#### 5.5.1 Disturbance types

The initial disturbance engine supports:

| Type | Meaning | Application |
| --- | --- | --- |
| Initial-state offset | Displaced angle, rate, or motor current at reset | Applied once before the first sample |
| Base torque | External torque about the driven vertical axis | Added to the base generalized force |
| Pendulum torque | External torque about the pendulum pivot | Added to the pendulum generalized force |
| Generalized impulse | Instantaneous angular momentum input | Applied as a velocity jump, not a numerically narrow torque pulse |
| Point force | Force at a declared point on the arm or pendulum | Converted by the configuration Jacobian to generalized torque |
| Sustained load | Constant or time-varying external torque/force | Applied for a finite interval |
| Parameter scenario | Different mass, COM, inertia, friction, or supply profile | Fixed for a run unless an explicit physical change is being studied |
| Fault scenario | Sensor, timing, driver, or supply abnormality | Routed through the appropriate sensor/actuator/runtime fault adapter |

Adding a weight before a run is a parameter scenario, not a disturbance.
Attaching, losing, or moving a weight during a run is a discontinuous physical
event requiring explicit momentum and energy handling; it must not be modeled
as an ordinary parameter assignment.

#### 5.5.2 Scenario event contract

Scenario files are versioned YAML validated against a schema. Each event has:

```text
DisturbanceEvent
  id:                 string
  enabled:            bool
  target:             BASE_TORQUE | PENDULUM_TORQUE | POINT_FORCE |
                      GENERALIZED_IMPULSE | SENSOR_FAULT |
                      ACTUATOR_FAULT | TIMING_FAULT | SUPPLY_FAULT
  start_time_s:       float64
  duration_s:         float64
  waveform:           STEP | RECTANGULAR_PULSE | HALF_SINE | SINE |
                      CHIRP | IMPULSE | SAMPLED_TABLE
  magnitude:          scalar or vector
  units:              explicit SI unit string
  frame:              mechanism frame identifier
  application_point_m:optional 3-vector
  direction:          optional unit 3-vector
  frequency_hz:       optional scalar or range
  phase_rad:          optional scalar
  seed:               optional uint64
  expected_outcome:   RECOVER | FAULT | LOSE_BALANCE | CHARACTERIZATION
  tags:               list[string]
```

`start_time_s` uses deterministic simulation time. Events with equal start time
are applied in stable file order and receive unique IDs. Deterministic events
must replay exactly from the manifest. Random disturbances use an event-specific
seed derived from the recorded run seed; no unrecorded global random state is
permitted.

For a point force $\mathbf F$ applied at position $\mathbf p(\mathbf q)$,
generalized torque is

$$
\boldsymbol\tau_{ext}=\mathbf J_p(\mathbf q)^T\mathbf F,
\qquad
\mathbf J_p=\frac{\partial\mathbf p}{\partial\mathbf q}.
$$

An ideal generalized angular impulse $\boldsymbol\Lambda$ changes velocity
according to

$$
\mathbf M(\mathbf q)
\left(\dot{\mathbf q}^{+}-\dot{\mathbf q}^{-}\right)
=\boldsymbol\Lambda.
$$

This avoids results that depend on the integrator step used to approximate a
Dirac impulse. Finite taps should normally use a rectangular or half-sine force
or torque with specified duration and total impulse.

#### 5.5.3 Fault injection

Physical disturbances modify the plant before integration. Faults modify only
their relevant boundary:

- sensor faults alter `RawSample` generation;
- timing faults alter sample/release scheduling;
- actuator faults alter the action actually applied by the backend;
- supply faults alter available bus voltage; and
- process/telemetry faults affect runtime services without modifying true plant
  state directly.

Every fault records both the requested injection and what the backend actually
applied. Safety tests include stuck ADC, rail ADC, encoder dropout/jump/reversal,
stale timestamps, skipped samples, duty clipping, forced COAST/BRAKE, voltage
sag, supervisor loss, and missed deadlines.

#### 5.5.4 Response metrics

Each scenario declares numeric pass/fail limits using some or all of:

- peak and RMS upright-angle error;
- peak arm excursion and angular rates;
- maximum duty, modeled/measured current, torque, and motor/driver energy;
- time spent saturated;
- maximum pendulum-energy deviation;
- recovery time to a declared angle/rate band, maintained for a dwell time;
- integral absolute error after disturbance onset;
- controller mode transitions and safety interventions;
- missed deadlines or invalid samples; and
- balance loss, defined by an explicit exit boundary and dwell time.

A scenario marked `RECOVER` fails if balance is lost or recovery exceeds its
limit. A deliberately unrecoverable scenario passes only if the expected safety
transition occurs within its response-time limit and the arm/current/travel
envelope is respected. The test suite must contain small recoverable taps,
near-boundary recoverable cases, boundary-crossing cases, and deliberately
unrecoverable disturbances.

The same scenario schema and event IDs are used by Python simulation, native
software-in-the-loop, logs, and replay. Hardware tests may reference a scenario
only when a calibrated external instrument can apply it; otherwise the scenario
remains simulation-only and must not imply that a physical tap was repeatable.

## 6. Motor, driver, and supply model

### 6.1 Full electrical model

Let $N$ be the reduction ratio defined as motor-shaft speed divided by arm
speed. Then

$$
\omega_m = N\dot\theta
$$

and the armature circuit is

$$
L_m\frac{di}{dt} = V_a - R_m i - K_e N\dot\theta.
$$

Motor torque transferred to the arm is initially

$$
\tau_m = N K_t i-\tau_{gear}(\dot\theta,i),
$$

where gearbox loss is an identified output-side torque. This form preserves
power direction and avoids an ambiguous scalar efficiency during regeneration.
After bidirectional data exists, a quadrant-aware efficiency model may replace
`tau_gear`; it must define motoring and back-driving separately and pass an
electrical/mechanical power-balance test. Reflected motor inertia $N^2J_m$ is
included in the effective driven-arm inertia exactly once. If a fitted
effective inertia already contains it, it must not be added again.

In SI units $K_t$ and $K_e$ have the same numerical value for an ideal motor,
but the configuration retains distinct names to support independently measured
values.

### 6.2 Quasi-static model

When $L_m/R_m$ is much shorter than the control period,

$$
i \approx \frac{V_a-K_eN\dot\theta}{R_m}
$$

and

$$
\tau_m \approx
\frac{NK_t}{R_m}\left(V_a-K_eN\dot\theta\right)
-\tau_{gear}.
$$

This form still models torque/current and back-EMF. It omits only the current
transient. The full and reduced models must be compared after $L_m$ is measured.

### 6.3 Average PWM and H-bridge

Bridge mode is part of the plant state transition, not merely telemetry. The
minimum model distinguishes these cases:

- **DRIVE:** signed PWM applies an average supply voltage;
- **BRAKE:** the motor terminals are shorted through the bridge and current
  produces dynamic braking;
- **COAST:** the bridge is high impedance after the recirculating current has
  decayed; and
- **STANDBY:** outputs are disabled and re-enabling may include a measured
  delay.

In DRIVE, use

$$
V_a = dV_{bus} - R_{drv}i - V_{drop}\tanh(i/i_\epsilon),
\qquad -1\le d\le1.
$$

In BRAKE, use the short-circuit electrical equation

$$
L_m\dot i=-(R_m+R_{brake})i-K_eN\dot\theta.
$$

For the first quasi-static COAST/STANDBY model, set $i=0$ and $\tau_m=0$. The
full electrical model must add a mode-specific diode-recirculation transient
derived from the TB6612FNG truth table rather than reuse the DRIVE voltage
equation. Dead time, regeneration, and asymmetric device drops are refinements,
but DRIVE, BRAKE, and COAST must be behaviorally distinct from the first
implementation.

The supply model may begin with fixed $V_{bus}$ and later use

$$
V_{bus}=\max(0,\ V_{oc}(SOC)-R_b i_{bus}).
$$

Here $i_{bus}$ is signed current at the battery, not armature current. For an
ideal averaged bridge in DRIVE, $i_{bus}\approx d i$; in BRAKE, COAST, and
regeneration it is determined by the active topology. Battery/BMS regeneration
acceptance must be configured explicitly. Undervoltage is a separate fault and
cutoff condition; it is not modeled by imposing an artificial voltage floor.

For BeagleBone Blue runs, $V_{bus}$ is nominally 6 to 8.4 V. A 12 V simulation
profile is retained only to reproduce the original STM32/lower-board assumption.

### 6.4 Limits and thermal proxy

The TB6612FNG does not provide a convenient motor-current measurement to the
controller. Simulation should nevertheless log true simulated current and
calculate:

$$
P_{cu}=i^2R_m, \qquad P_{drv}\approx i^2R_{drv}+|i|V_{drop}.
$$

A first-order winding/driver temperature proxy can later be added. Current and
thermal limits in simulation are not proof of hardware protection; initial
hardware tests require an external current-limited supply and external current
measurement. Before unrestricted motion, use a fuse or independent current
limit selected below the safe connector/wiring current. The TB6612FNG does not
actively regulate motor current, so the plant
equations must not clip calculated current to a configured safety value. The
Phase 2 runner instead logs `motor_current_limit_exceeded` against a separately
configured monitor threshold. A later safety supervisor may respond by changing
the bridge command, but it must preserve the unconstrained modeled current in
telemetry and must not masquerade as physical current regulation. Retaining
current sensing for operation is strongly preferred because model-based
limiting cannot protect against a jam or model error.

## 7. Mechanical dynamics

### 7.1 Geometry

Let:

- $r$ be the distance from the base axis to the pendulum pivot;
- $m_p$ be total moving pendulum mass;
- $l_p$ be the pendulum center-of-mass distance from its pivot;
- $J_p$ be pendulum inertia about its pivot;
- $J_r$ be driven-arm, hub, gearbox, reflected-motor, and attached-load inertia
  about the vertical base axis; and
- $b_r$, $b_p$ be viscous damping at the base and pendulum pivots.
- $\tau_{c,p}$ be measured pendulum-pivot Coulomb friction; and
- $\omega_\epsilon$ be its numerical sign-regularization velocity.

With radial and tangential unit vectors $\mathbf e_r$ and $\mathbf e_t$, the
pendulum center of mass is

$$
\mathbf p_p = r\mathbf e_r + l_p(\sin\alpha\,\mathbf e_t-
\cos\alpha\,\mathbf e_z).
$$

This definition makes $\alpha=0$ the hanging equilibrium.

### 7.2 Coupled nonlinear equations

Implement the model in manipulator form:

$$
\mathbf M(\mathbf q)\ddot{\mathbf q}+
\mathbf h(\mathbf q,\dot{\mathbf q})+
\mathbf g(\mathbf q)+
\mathbf f(\dot{\mathbf q})=
\begin{bmatrix}
\tau_m+\tau_{\theta,ext}\\
\tau_{\alpha,ext}
\end{bmatrix},
\qquad
\mathbf q=\begin{bmatrix}\theta\\\alpha\end{bmatrix}.
$$

For the commonly used reduced Furuta model, define

$$
A=J_r+m_pr^2,\quad B=J_p,\quad C=m_prl_p,\quad D=m_pgl_p.
$$

Then a useful implementation form is

$$
\mathbf M=
\begin{bmatrix}
A+B\sin^2\alpha & C\cos\alpha\\
C\cos\alpha & B
\end{bmatrix},
$$

$$
U=-B\sin(2\alpha)\dot\theta\dot\alpha
  +C\sin\alpha\dot\alpha^2-b_r\dot\theta
  +\tau_m+\tau_{\theta,ext},
$$

$$
V=\frac{B}{2}\sin(2\alpha)\dot\theta^2
  -D\sin\alpha-b_p\dot\alpha
  -\tau_{c,p}\tanh(\dot\alpha/\omega_\epsilon)
  +\tau_{\alpha,ext},
$$

$$
\begin{bmatrix}\ddot\theta\\\ddot\alpha\end{bmatrix}
=\mathbf M^{-1}\begin{bmatrix}U\\V\end{bmatrix}.
$$

The implementation must derive or independently verify its chosen inertia
definitions; published Furuta equations differ over whether rod lengths are
full lengths or COM distances and whether $J_p$ is about the COM or pivot. Unit
tests against the Lagrangian energy and the Cazzolato/Prime model are mandatory.
Add linearization tests at both $\alpha=0$ and $\alpha=\pi$ to verify gravity,
coupling, input polarity, units, and eigenvalue signs. No parameter should be
copied from a Quanser model into this mechanism.

This displayed mass matrix is a **reduced model**, not a general rigid-body
formula. It assumes the pendulum and attached weights can be represented by the
stated scalar transverse pivot inertia and that inertia about the pendulum's
own longitudinal axis is negligible or symmetry makes its contribution
irrelevant. Arbitrary finite, off-axis weights require a full inertia-tensor
derivation; merely changing scalar $J_p$ is then insufficient because their
orientation also changes base-axis inertia and coupling.

#### 7.2.1 Independent Furuta-equation audit

A December 2026 audit compared this implementation with two independent
MATLAB/Simulink Furuta models: `feippolito/Furuta-Simulation` and
`AngeloDamante/Furuta_pendulum`. Those references define zero pendulum angle at
upright. Substituting their coordinate $q=\pi-\alpha$ into their published
Euler--Lagrange equations reproduces this section's mass matrix and every
velocity-coupling, gravity, damping, and motor-torque sign. A direct numerical
comparison over 10,000 random states and torques agreed to
`2.3e-13 rad/s^2`; `test_equations_match_upright_zero_furuta_reference_coordinates`
retains a readable independent-form regression. The lossless energy test and
finite-difference linearization tests also pass. The reduced nonlinear equation
structure is therefore not the leading explanation for the measured swing-up
mismatch.

The audit instead exposes a parameter-model boundary. With the nominal motor
constants and the bare-plate lower-bound arm inertia, the detached-arm model
predicts `46.933 rad/s^2` per applied volt-duty. The retained Blue experiments
measured direction-dependent gains of only `14.115/15.043 rad/s^2` detached and
`6.415/5.896 rad/s^2` with the pendulum attached near hanging. The detached
ratio is about 0.30--0.32 of the ideal prediction, independently consistent
with the later roughly 0.35 swing-amplitude sensitivity. This agreement does
not identify a 30% gearbox efficiency: the acceleration ratio jointly contains
unmodeled reflected drivetrain inertia, gearbox loss, Coulomb friction,
driver behavior, and direction asymmetry.

The external references likewise use a composite measured system inertia or
fit motor/friction coefficients; they do not combine an ideal gearbox with a
known bare-arm lower bound and treat the result as identified. Our nominal
coupled profile still does exactly that. Its `J_r` omits the hub, sensor body,
mounting hardware, gears, and motor inertia reflected by $N^2$, while the motor
model multiplies torque by the ideal 20:1 ratio. The existing lumped hardware
fits remain intentionally separate because no current measurement can uniquely
divide their acceleration gain into torque and inertia. Consequently the next
model-identification step must promote a versioned *effective coupled drive*
model, preserving direction-dependent gain and loss, rather than modifying the
verified Furuta coupling equations or relabeling a fitted scalar as $K_t$.

The paired experiments provide a stronger structural check than either gain
alone. Averaging command directions, the measured attached-to-detached gain
ratio is approximately `6.155 / 14.579 = 0.422`. At the hanging equilibrium,
the Furuta mass matrix predicts the corresponding arm-acceleration ratio

$$
\frac{J_r}{A-C^2/B}=0.426,
$$

or `19.98 / 46.93` using the committed parameters. Agreement within about one
percent is evidence that the pendulum's incremental inertia and coupling are
represented well near hanging. Both absolute gains remain high by the same
roughly threefold factor. This local comparison therefore points more strongly
to a common effective-drive conversion/loss than to an error in coupled
pendulum inertia. It does not eliminate reflected drivetrain inertia because
the fitted gains and nominal inertias are not independently identifiable, but
it makes a wholesale change to the mechanical equations particularly poorly
supported.

The promoted `detached-arm-identified-v2` profile implements that boundary.
`CharacterizedMotor` evaluates direction-specific DRIVE, COAST, and BRAKE
acceleration ratios and multiplies them by the documented reference inertia to
produce generalized arm torque. The coupled Furuta mass matrix remains
unchanged. Because empirical moving loss is already present in that torque,
the characterized prediction path suppresses the plant's separate arm-viscous
term; adding both would count the same loss twice. Electrical current remains
the output of the provisional quasi-static winding model and is labeled as a
diagnostic rather than the source of characterized torque.

The same effective-drive predictor is available as an explicit option in the
Python and native nonlinear estimators. It is not enabled implicitly: a caller
must select the characterized profile so historical replay retains its exact
model identity. Static breakaway also remains separate. At rest the simulator
can clamp a command that cannot overcome nominal moving Coulomb loss, but it
does not claim to reproduce the measured rotor-position dependence; the v2
profile records the intermittent and reliable duty bands as evidence.

The first v2 no-capture sweep showed that the legacy swing-up tuning does not
transfer: no 10--35% case reached capture. A diagnostic 40% hybrid grid found
capture candidates, but none met final balance acceptance; the best captured
case retained about 1.20 degrees upright error. The likely missing controller
feature is an inverse moving-Coulomb/breakaway mapping around zero LQR command.
The implemented mapping adds 0.298 V for positive and 0.452 V for negative
linear requests, then applies the unchanged physical-duty slew and saturation.
The observer is propagated with the equivalent linear voltage after removing
the compensation that actually passed through the slew limiter. Python and
native implementations therefore retain matching observer input semantics.

The selected v2 case captures at 8.535 s and balances for the remaining 6.455
s, finishing within 0.27 degrees in Python and 0.36 degrees in native C++.
Both satisfy nominal acceptance. Robustness remains limited: only the selected
candidate among the original 60-point tuning grid passes, and only 4 of 17
fixed-controller uncertainty cases pass. The v2 profile is therefore a
simulation milestone, not a robust-control claim or powered-test authority.

Physical capture replay adds a sharper constraint. Genuine three-sample
upright windows in the latest powered trace carried at least 3.96 rad/s of
pendulum rate. Isolated lower-rate samples were estimator dips and correctly
failed the existing dwell. Simply widening the entry threshold to
3.9--4.25 rad/s makes the nominal simulated LQR handoff unstable, regardless
of tested exit hysteresis through 6 rad/s. Capture eligibility and controller
recoverability are thus different requirements: a threshold must not declare
a state captured when the balance controller cannot recover it. The next
hybrid revision needs an explicit energy-removal/capture-braking phase between
SWING_UP and LQR BALANCE; it must retain coherent dwell and reject isolated
rate artifacts.

The implemented candidate retains the existing mode enumeration but gives
CAPTURE an active, bounded pre-LQR responsibility. A wider capture-brake entry
starts rate-proportional energy removal; wider exit hysteresis returns control
to SWING_UP when the attempt leaves its recoverable neighborhood. Independently,
the original narrow entry boundary counts three consecutive low-rate releases.
Only completion of that dwell resets and transfers authority to the observer/LQR
controller. Thus a single estimator-rate dip can cause at most a bounded brake
request and cannot declare BALANCE. All gain, duty, slew, angle, pendulum-rate,
and arm-rate limits are explicit versioned configuration shared by Python and
native C++.

The first Blue trial showed why local pendulum-rate feedback is insufficient
for this non-collocated mechanism. CAPTURE removed pendulum energy on average,
but its first below-target attempt reversed short of upright. Later attempts
returned to the 3x far-angle SWING_UP energy target after leaving the local
capture envelope, replacing the energy just removed. The fixed physical profile
therefore initially disabled capture braking while alternatives were evaluated.

The first persistent-energy prototype did not produce a stable overlap with the
current LQR basin and was rejected. The retained local-brake design instead adds
an admission invariant: estimated pendulum energy must be at least the physical
upright target before CAPTURE can remove energy. This directly prevents the
observed below-target reversal without weakening angle/rate dwell. Pendulum
energy is computed from the same mass, COM, inertia, and gravity parameters as
swing-up; the threshold is an explicit versioned scale. Exact replay skips the
known below-target attempt, and Python/native simulation parity qualifies this
candidate for the next attended bounded physical run.

Repeated physical no-handoff runs later exposed a limit cycle that the local
brake could not reliably escape. The pendulum crossed upright roughly 26 times
per 15-second run at about 9--10 rad/s; powered swing-up then restored the
energy removed near upright. At the armed deadline, removing motor drive often
let the pendulum coast close to the qualified capture region. The deployable v2
profile therefore supports an optional passive coast-to-capture subphase within
CAPTURE. Entry still requires the same broad angle/rate and minimum-energy
qualification, but the bridge then commands true electrical `COAST` rather
than rate-proportional drive. CAPTURE stays latched across the former 80-degree
angle exit so later rotations can be evaluated against the unchanged narrow
three-release LQR entry window. Separate passive-coast safety bounds of 35 rad/s
pendulum rate and 15 rad/s arm rate remain active, and a three-second timeout returns authority to
a freshly reset SWING_UP child. Other profiles default this feature off with a
zero timeout. This change targets capture probability; it does not loosen the
empirically qualified 3.5 rad/s balance admission boundary or alter BALANCE.

The first repeat exposed why the active-brake exit rates cannot serve as coast
safety limits. A 16 rad/s threshold ended each coast as gravity accelerated the
pendulum toward bottom, causing about two dozen CAPTURE-to-SWING_UP cycles that
replenished energy. Those 16/9 rad/s values remain valid for local active-brake
hysteresis, but coast now uses the true 35/15 rad/s controller safety envelope
so it can traverse bottom and evaluate a later upright crossing.

Full-rotation coast then exposed a second limitation in the independent capture
box. It correctly waited across a three-second passive interval and later
handed off at +2.55 degrees and -2.92 rad/s, but BALANCE crossed its 25-degree
exit after 230 ms. The earlier +2.00-degree/-2.86-rad/s handoff failed the same
way. In contrast, physically sustained handoffs approached upright with 71--191
ms of angle/rate lead; recent failed handoffs retained only 12--39 ms. The v2
profile therefore adds a symmetric 60-ms directional lead gate inside the
existing narrow box. With wrapped upright error `e` and pendulum rate `w`, a
sample qualifies only when `e*w <= 0` and `|e| >= 0.060|w|`. This admits an
approach early enough for LQR authority to act, rejects motion already passing
away from upright, and still requires three coherent samples. The box limits,
coast timeout, and safety bounds remain independent safeguards.

An active terminal-state capture controller is a suitable eventual replacement
for passive coast, but it requires verified local dynamics. The maintained
`capture-model-validation` tool resets the nonlinear plant throughout powered
logs and scores exact-input predictions by horizon and controller phase. On the
three phase-aware qualification runs, 100-ms pendulum errors were 0.204 rad and
2.475 rad/s in COAST, and 0.161 rad and 1.870 rad/s in SWING_UP. Held-out COAST
errors increased to 0.265 rad and 3.080 rad/s. These errors are too large relative
to the 15-degree/3.5-rad/s capture envelope for model-predictive terminal-state
control. The present model remains useful for qualitative design and balance
linearization, but powered capture MPC is blocked on coupled short-horizon
identification and held-out validation. Receding-horizon implementation should
begin only after the 100-ms terminal-state target documented in the
characterization plan is met.

The first passive fit confirms that more optimization of the existing constants
is insufficient. It halved development angle error, but held-out 100-ms
pendulum error remained 0.287 rad / 2.724 rad/s and three loss parameters hit
their 4x bounds. The candidate is therefore rejected and is not propagated into
simulation or control configuration. Capture identification must next use a
purpose-designed bidirectional, multi-energy coast dataset; a local empirical
discrete model is preferred if the reduced physical structure still cannot
generalize.

That run reached BALANCE from a high-quality 6.03-degree, -0.23 rad/s handoff,
then the untransformed LQR drove the pendulum away from upright in four samples.
The observer/LQR therefore gained an explicit `pendulum_measurement_sign` at
its measurement boundary. That first hypothesis reflected both pendulum
position innovation and observer-derived rate. Later physical handoffs showed
that whole-coordinate mapping to be incomplete; the final empirical mapping is
described below. Raw estimation, swing-up energy, and safety magnitudes were
never transformed.

The next physical run exposed a separate estimator concern before BALANCE:
central-track ADC motion coherently reversed while the imperfect nonlinear
plant predictor continued through the reversal. Innovation rejection alone
would discard the better evidence until the runtime lost pendulum validity.
The estimator therefore runs the same bounded six-sample reacquisition test on
central-track disagreements before the 20-rejection timeout. It may reanchor
only when successive decoded positions satisfy the configured step and rate
bounds and, before topology has been established by a wrap, remain within the
configured 0.5-rad prediction neighborhood. Accepted ordinary corrections
cancel a partial candidate. Floating endpoint codes remain governed by the
separate directed endpoint policy, so this change does not treat dead-zone
samples as evidence of a central-track reversal.

With that estimator correction deployed, the reflected LQR reached BALANCE.
Its first 20%-authority trial reduced an 11.6-degree handoff toward upright but
remained saturated and lost the local region after 190 ms. A later, better
2.7-degree handoff revealed the more important defect: the observer initialized
its rate states to zero despite a qualified -1.74 rad/s incoming pendulum rate.
It therefore generated the wrong initial transient and exited after 35 ms.

On first balance entry, the observer now seeds valid arm and pendulum rates
from the nonlinear estimator. This is a one-time
initial condition; all subsequent corrections still use positions only.
Counterfactual replay reverses the first request from +10% to -10%, and the
characterized plant recovers the measured handoff for three seconds at the
existing 40% cap with 0.719 A provisional peak modeled current. No authority
promotion is needed, and modeled current remains diagnostic rather than
protective.

The first powered run with rate-aware initialization completed its full
3,000-release deadline without faults or estimator rejection, but never handed
off: its best three-release upright window required 4.824 rad/s while the entry
limit remained 2.5 rad/s. Repeating the threshold analysis with rate-aware
initialization changes the result. Nominal native simulation remains balanced
through 5.5 rad/s entry, and 5.0/6.0 rad/s entry/exit gives matching
Python/native acceptance and 5/17 fixed uncertainty cases accepted. The
three-release dwell,
angle boundary, arm-rate boundary, and 40% output envelope remain unchanged.

The first 5 rad/s physical handoff then separated position and rate polarity.
At -4.23 degrees and -4.29 rad/s, whole-coordinate reflection commanded
negative duty and accelerated the pendulum farther negative. An interim profile
therefore kept the observer and rate in the raw measured coordinate while
negating position gain. The next opposite-direction handoff showed that this
one-sided inference was also incomplete.

The first separated-polarity physical response confirmed positive braking but
showed insufficient damping ratio: rate fell from -4.45 to roughly -2.1 rad/s
before position feedback reduced duty and the pendulum continued past the exit
angle. The physical profile therefore applies a provisional 1.15 multiplier to
the pendulum-rate gain, the smallest captured-trajectory replay value that
maintains braking authority. This is empirical local tuning; it is represented
by the shared versioned hybrid configuration without changing physical output
limits or the underlying LQR design artifact.

At -11.69 degrees and +3.96 rad/s, that profile correctly braked through zero
but its reversed position term kept commanding negative duty and drove the
pendulum out the other side. The retained physical mapping is now: raw measured
coordinate for observer initialization, nominal position-gain polarity, and
1.15 times nominal pendulum-rate gain. Captured-trajectory replay switches from
braking to recovery after the rate reversal, and native regression covers both
directions. A coupled linear model must still be reidentified before treating
this empirical mapping as a new theoretical LQR design.

This mapping produced the first sustained physical end-to-end result: swing-up
handed off at -11.67 degrees and +4.32 rad/s, then BALANCE remained active for
11.265 s through the experiment deadline with zero faults or estimator
rejections. Final error was -0.45 degrees; final-second RMS/peak error was
1.76/4.08 degrees, and duty saturation occupied 0.84% of balance releases.
This is a qualified baseline for the tested unit and envelope, not yet a robust
controller claim.

### 7.3 Friction and rotation topology

Begin with viscous friction. Add smooth Coulomb/Stribeck friction only after
hardware data supports it:

$$
\tau_f=b\omega+\left(\tau_c+
(\tau_s-\tau_c)e^{-(|\omega|/\omega_s)^2}\right)
\tanh(\omega/\omega_\epsilon).
$$

Three 200 Hz passive free-decay captures with the arm physically restrained
now support the pendulum Coulomb term. Their turning-point amplitudes decreased
by `0.518 +/- 0.188 degrees` per half-cycle, implying approximately
`0.00044 N m` pivot torque. The versioned `restrained-decay-v1` profile uses
that torque with `tanh` regularization at `0.01 rad/s` and zero residual viscous
damping. This is a sliding-friction model; exact zero-velocity stiction remains
a future complementarity/state-machine refinement.

The installed arm and pendulum permit unlimited complete rotations and
reversals. The pendulum analog signal crosses the rotating joint through a slip
ring, so neither coordinate has a cable-winding or hard-stop travel boundary.
Both plant coordinates remain continuous and unwrapped. Controllers wrap only
derived orientation errors when needed. Simulation safety scenarios therefore
limit speed, acceleration, current, temperature, and swept-volume access rather
than absolute accumulated position. Optional hard-stop mechanics apply only to
a future mechanically different configuration and must not be enabled for this
unit.

## 8. Added pendulum mass model

### 8.1 Initial point-mass scope

Let the bare pendulum have mass $m_0$, COM distance $l_0$, and inertia about its
own COM $J_{0,c}$. Let an added mass $m_a$ have its center at distance $r_a$
from the pivot and inertia about its own COM $J_{a,c}$. Then

$$
m_p=m_0+m_a,
$$

$$
l_p=\frac{m_0l_0+m_ar_a}{m_p},
$$

and the total pivot inertia is

$$
J_p=J_{0,c}+m_0l_0^2+J_{a,c}+m_ar_a^2.
$$

For multiple weights, replace the added-mass terms with sums. The first
simulator release explicitly treats each compact added weight as a point mass,
so $J_{a,c}=0$. This is acceptable only when the weight dimensions and off-axis
placement are small enough relative to $r_a$ for the resulting error budget.
Every experiment records the weight ID, measured mass, dimensions, orientation,
and mounting distance. Controller gains may be indexed by mass configuration,
but robustness must also be tested across uncertainty in all three derived
values.

### 8.2 Full rigid-weight extension

A cylindrical, rectangular, or deliberately off-axis weight must not be made
"exact" merely by substituting its scalar inertia into the reduced equations.
Represent it with a body-frame inertia tensor $\mathbf I_{a,c}$, rotate that
tensor into the mechanism frame, translate it with the parallel-axis theorem,
and rederive the kinetic energy and complete $\mathbf M$, $\mathbf h$, and
$\mathbf g$. Promote this extension when a dimension-based error estimate or
measured trajectory residual shows the point-mass approximation is inadequate.

## 9. Sensor and I/O emulation

### 9.1 Base quadrature encoder

The maintained STM32 firmware assumes 1040 quadrature counts per arm
revolution, while manual testing of the installed mechanism through Blue
E1/eQEP0 measured approximately 1080 counts per arm revolution. The simulator
uses 1080 as its working default. The simulated raw count is

$$
n_\theta=\operatorname{round}\left(
s_\theta\frac{N_{cpr}}{2\pi}(\theta-\theta_0)\right),
$$

where $s_\theta\in\{-1,+1\}$ is the measured direction. Optional effects are
missed edges, illegal transitions, wraparound, counter reset, latency, and
timestamp jitter. Velocity is estimated from counts; it is not treated as a
direct measurement.

### 9.2 Pendulum potentiometer and ADC

The mechanism rotates continuously, but the three-terminal WDD35D4-5K
potentiometer may have a resistive-track gap or electrically invalid sector.
Marketplace claims of 360-degree rotation establish mechanical motion, not a
trustworthy 360-degree electrical angle. Let $\alpha_e$ be mechanical angle
modulo one revolution on a measured valid electrical sector, with usable
endpoints $\alpha_{min}$ and $\alpha_{max}$. Before quantization:

$$
z_\alpha=\operatorname{clip}\left(
s_\alpha\frac{\alpha_e-\alpha_{min}}
{\alpha_{max}-\alpha_{min}}+b_\alpha,\ 0,\ 1\right),
\qquad V_w=V_{exc}z_\alpha+v_n,
$$

followed by optional analog RC dynamics,

$$
\tau_{RC}\dot V_f+V_f=V_w,
$$

and ADC conversion,

$$
n_\alpha=\operatorname{clip}\left(
\operatorname{round}\left((2^{12}-1)\frac{V_f}{V_{ref}}\right),
0,4095\right).
$$

Calibration maps each valid ADC branch to wrapped angle. For the installed
sensor after mechanical indexing, counts at down, 9 o'clock, upright, and
3 o'clock were 3933, 2855, 1806, and 746. A linear fit is

$$
n_\alpha = 3926.5 - 11.7889\alpha_{deg},
$$

with residuals no larger than 11 counts at those four points. It implies a
347.361-degree valid span and a 12.639-degree invalid sector centered 20.613
degrees before downward. Counts decrease in the tested 6-to-9-to-12-to-3
direction; the final physical frame mapping remains a separate polarity
calibration.

The gap does not produce a trustworthy rail code. Its disconnected wiper
floats and generates apparently random values across the entire ADC range, so
raw count alone cannot declare a sample valid. Plausibility, predicted angle,
maximum rate, temporal consistency, and bounded propagation are required.

The implemented
stateful estimator unwraps valid successive angles into a continuous coordinate
and propagates the last measured rate through an invalid sector for a bounded
configured interval. Raw ADC validity remains clear during propagation; the
estimated position/rate remain valid only until that interval expires. On
recovery it selects the revolution nearest the predicted angle. The sensor
model injects deterministic full-range pseudo-random counts while inside the
measured track gap, plus configurable count noise and periodic slip-ring
dropouts, rather than joining electrical endpoints with an artificial valid
seam. Its default gap geometry, polarity, and scale are measured values; noise,
dropout, latency, and dynamic behavior remain sensitivity assumptions.

The proposed BeagleBone connection uses the 1.8 V ADC reference rail for both
$V_{exc}$ and $V_{ref}$. If that rail can safely source the potentiometer, the
measurement is nominally ratiometric, so reducing excitation from 3.3 V does
not reduce ideal count-per-angle resolution. This must be verified; reference
source impedance, correlated reference noise, and load-induced disturbance may
break the ideal assumption. The model should support gain error, wiper noise,
nonlinearity, travel dead zones, disconnect-to-rail faults, and ADC sample
delay.

The STM32 code averages 15 immediately consecutive conversions. This reduces
uncorrelated conversion noise but is not a well-defined low-pass filter over
control intervals. The new implementation should use a documented analog RC
network plus a timestamp-aware digital estimator, with coefficients derived
from sample rate and desired bandwidth.

### 9.3 Timing and I/O behavior

Simulation observations must be generated only at configured sample instants.
The controller must not see the continuous true state. Support:

- zero-order-held duty;
- one or more sample periods of actuation delay;
- sensor read skew;
- timestamp jitter;
- skipped observations; and
- delayed Python telemetry that does not delay the controller.

## 10. Controller software architecture

### 10.1 Components

```text
Input pipeline
  Calibration       RawSample -> calibrated SI angles
  StateEstimator    calibrated angles -> EstimatedState

Controller
  ModeManager       disarmed/swing-up/capture/balance/fault transitions
  ControlLaw        STM32-compatible PD, energy+LQR, or experimental law
  SafetySupervisor  limits, validity, timeout, deadline, and arm envelope
  OutputLimiter     duty/rate/current-model limits and bridge mode
```

Each component has a narrow interface and may be selected by configuration:

```text
Backend.acquire()                         -> RawSample
Calibration + Estimator.update(raw, dt)  -> EstimatedState
Controller.step(state, dt)               -> requested Action
SafetySupervisor.filter(state, action)   -> permitted Action
OutputLimiter.observe_raw_sample(raw)    -> current bus context
OutputLimiter.apply_limits(action, dt)   -> applied Action
Backend.apply(action)
```

The pipeline order is fixed even when an individual implementation is swapped.
A controller cannot read hardware, a backend cannot select a control law, and
an estimator cannot command an actuator. Production-candidate estimators and
controllers are dependency-light C++ modules linked into the native daemon and
exposed to Python through bindings for simulation and parity tests. Python-only
reference or experimental modules may run in simulation, but they are not
eligible for hardware deployment until ported and parity-tested.

The native interfaces begin with these conceptual contracts:

```cpp
class Estimator {
public:
    virtual EstimatedState update(const RawSample&, double dt_s) = 0;
};

class Controller {
public:
    virtual Action step(const EstimatedState&, double dt_s) = 0;
};

class Backend {
public:
    virtual RawSample acquire() = 0;
    virtual void apply(const Action&) = 0;
};
```

Concrete real-time interfaces may avoid virtual dispatch, allocation, and
exceptions, but must preserve these ownership boundaries.

The in-process safety supervisor has final software authority and can replace
any control action with COAST, BRAKE, or STANDBY. The configured fault response
is state dependent: abrupt BRAKE may be less safe than COAST at high mechanical
energy. Controller modes and transition reasons are always logged. This
software authority does not protect against a frozen process; independent
motor-disable hardware is specified in [Safety requirements](#20-safety-requirements).

### 10.1.1 Modes and replaceable modules

The mode manager owns the high-level state machine:

```text
DISARMED -> CALIBRATE -> CHARACTERIZE -> SWING_UP -> CAPTURE -> BALANCE
    ^             |             |            |          |          |
    +-------------+-------------+------------+----------+------ FAULT
```

Not every run visits every state. Sensor calibration may use ADC only; manual
encoder characterization requires no motor; motor characterization may require
the motor, arm encoder, and battery voltage but not the pendulum sensor. Each
experiment module declares required capabilities instead of assuming a fully
connected mechanism:

```yaml
requires:
  motor: true
  arm_encoder: true
  pendulum_adc: false
  battery_voltage: true
```

`RawSample` retains a fixed field layout and explicit validity flags. A disabled,
missing, stale, or faulted channel is marked invalid; it is never represented by
a plausible zero. The native safety supervisor validates an experiment's
capabilities before arming and remains authoritative in characterization modes.

### 10.2 Python phase

Python supplies the deterministic simulator, plant models, reference
estimators/controllers, experiment runner, system identification, plots, and
replay tools. Simulation time is supplied by the runner rather than read from
the wall clock. Python may define new experimental control laws for rapid
iteration, but hardware experiments send bounded recipes to the native daemon;
Python never streams timing-sensitive motor commands or owns the final safety
response.

### 10.3 Native phase

Migrate the controller core to dependency-light C++ when algorithms stabilize:

- compile it as a Python extension (preferably pybind11) for simulation and
  regression tests;
- link the same source directly into a BeagleBone real-time daemon;
- use `librobotcontrol` only in the hardware adapter;
- use a fixed 5 ms absolute-time loop and evaluate `SCHED_FIFO`, `mlockall()`,
  CPU affinity, and an RT/preemptive kernel against a measured latency budget;
- allocate all memory before arming; and
- put logging/plotting and network access in a non-real-time process.

The first host binding now exposes the native disabled and manual diagnostic
controllers through `pidpendulum.native_controller`. Its Python classes only
translate `EstimatedState` and `Action` contracts; they contain no control law.
The Pixi host build enables this pybind11 module, while Blue builds omit it and
link the same C++ controller classes directly into the runtime. Future balance
and swing-up classes must follow this pattern rather than acquire independent
Python implementations for deployment.

Do not assume that scheduling policy alone provides real-time behavior. Freeze
the OS/kernel baseline; audit blocking calls, page faults, priority inversion,
and library access; assign required capabilities without running unrelated code
as root; measure end-to-end worst-case execution time and release-to-actuation
latency under CPU, I/O, and network load; and define a missed-deadline response.
CPU isolation or PREEMPT_RT becomes a requirement only if the measured budget
cannot be met reliably with the selected standard image.

The official Robot Control Library exposes ADC, motor, eQEP encoder, PRU
encoder, timing, filters, and process-control functions. Prefer eQEP encoder
channel 1 for this application; channel 4 uses PRU decoding and is unnecessary
unless the connector assignment changes.

### 10.4 Python supervisor

The Python supervisor handles configuration, experiment scripts, safe arm/disarm
requests, parameter sweeps, log conversion, plots, and dashboards. It talks to
the native daemon over a Unix-domain socket on the Blue and through an SSH-driven
remote client from the Mac. A passive monitoring disconnect need not stop an
otherwise authorized stable controller. Every characterization, swing-up, and
initial balance experiment does require an explicit renewable command lease;
lease expiration causes the native state machine to execute the configured safe
transition and prevents a new arm operation.

### 10.5 Authority, lease, and watchdog architecture

The safety design uses four independent layers. They address different failure
domains and must not be described collectively as a generic "watchdog."

| Layer | Owner and mechanism | Failure detected | Required response | Limitation |
| --- | --- | --- | --- | --- |
| Supervisor command lease | Native daemon compares a monotonic expiry against renewals from the local Python supervisor | Python crash, IPC failure, abandoned experiment, or lost renewal | Latch `supervisor_expired`, command the configured safe bridge mode, and require explicit reset plus re-arm | Cannot act if the native process or kernel stops running |
| AM335x hardware watchdog | systemd/PID 1 exclusively services `/dev/watchdog0` (`OMAP Watchdog`) | PID 1, kernel, scheduler, or broader userspace failure that prevents hardware keepalive | Reset the Blue | Resets the processor; it does not directly disconnect motor power |
| External motor-power watchdog | Independent circuit, safety MCU, relay, or load switch receives a bounded heartbeat from the native daemon | Daemon, OS, CPU, GPIO heartbeat, or Blue power-domain failure | Remove motor power or force TB6612 STBY independently of Linux | Requires separate hardware, wiring, and bench validation |
| Physical cutoff | Operator-accessible switch outside the swept volume | Any observed unsafe condition | Directly remove motor power | Depends on operator access and reaction; it is not autonomous protection |

The first connected-test admission contract encodes these as independent
causes rather than one broad acknowledgement. Even its restricted 2%/50 ms
recipe remains denied unless a tested external circuit removes motor power or
forces STBY within 250 ms; the service watchdog and OMAP reset watchdog do not
satisfy that field because neither independently controls the bridge supply.

The reproduced Blue exposes `/dev/watchdog0` as the AM335x OMAP hardware
watchdog and `/dev/watchdog1` as Linux `softdog`. On the reproduced Debian
Buster image, both reported a 60 s default timeout, the OMAP watchdog was
inactive, and `nowayout` was disabled. These observations describe the current
baseline, not the production configuration. `/dev/watchdog1` is not an
acceptable substitute for the OMAP watchdog because a kernel failure can also
stop the software timer.

Only one component may own `/dev/watchdog0`. The planned deployed arrangement
uses systemd `RuntimeWatchdogSec` to service the hardware watchdog. The native
daemon separately uses the service-level systemd watchdog protocol so PID 1 can
detect and restart a stalled daemon. Direct daemon ownership of `/dev/watchdog0`
must not be combined with systemd ownership. Exact timeouts remain provisional
until reset duration, boot output behavior, filesystem recovery, and external
motor-power removal have been measured.

#### 10.5.1 Supervisor lease semantics

The lease uses only the Blue's monotonic clock; wall-clock time and Mac/Blue
clock synchronization never determine authority. `START` creates a new lease
generation only after configuration, capability, self-test, and explicit arm
checks pass. Each renewal carries that generation and a strictly increasing
sequence number, preventing a delayed message from reviving an old experiment.
The daemon records receipt time and sets

$$
t_{expiry}=t_{receipt}+T_{lease}.
$$

The initial target is `T_lease = 500 ms`, renewed at least every `100 ms` by a
supervisor running locally on the Blue. Those values are conservative design
defaults, not yet characterized limits. A remote Mac may request or observe an
experiment, but an SSH/network round trip must not be the timing path that keeps
motor authority alive.

At the first 200 Hz release for which `now >= t_expiry`, the daemon latches
`Fault::supervisor_expired` and applies the configured safe transition. A late
renewal, client reconnection, daemon restart, or board reboot cannot clear the
fault or re-arm output. Recovery requires safe-state verification, an explicit
fault reset, a new lease generation, and a new arm request. Passive monitoring
does not renew the command lease.

The initial local supervisor protocol is versioned as `PDP/1`. It accepts
bounded `CONFIGURE`, `START generation`, `RENEW generation sequence`, `STOP`,
`RESET`, `STATUS`, and `SHUTDOWN` commands over a same-user Unix socket. IPC
acknowledges queue admission only; Python must observe `STATUS` before assuming
a transition completed. The control thread consumes a fixed-capacity SPSC ring,
and telemetry uses a fixed triple buffer, so a slow or failed client cannot
block the 200 Hz path. Socket disconnect alone neither renews nor immediately
revokes a lease; absence of valid renewals causes deterministic expiry.

Runtime schema version 1 now carries explicit `lease_duration_ns` and
`lease_renewal_period_ns` fields and rejects a renewal period that is not
strictly shorter than the lease. This deployment profile applies only to the
no-I/O daemon; motor-capable experiment schemas must still define which modes
require a renewable lease.

#### 10.5.2 Watchdog ownership and shutdown

The native daemon must never perform blocking watchdog or IPC work in the 200 Hz
control step. Its IPC thread sends `WATCHDOG=1` only after observing a newly
published control sequence; a frozen control thread therefore stops keepalives
even if socket polling remains alive. The main thread sends `READY=1` only after
the supervisor socket is listening and realtime setup succeeds. systemd owns
hardware keepalive. Orderly disarm first establishes
the physical safe output, then revokes the lease, stops external heartbeat, and
exits. SIGTERM follows the same safe-output path. SIGKILL or a frozen process
cannot execute cleanup, so the external motor-power watchdog—not STANDBY and not
the OMAP reset alone—is the required protection.

The service must not automatically arm after restart. Boot, watchdog reset,
brownout, daemon restart, and supervisor reconnection all begin DISARMED with no
valid lease. A systemd restart limit must prevent an uncontrolled restart loop.

#### 10.5.3 Safety validation and acceptance criteria

With M1 disconnected, tests must deliberately exercise lease expiry, malformed
and replayed renewals, IPC loss, SIGTERM, SIGKILL, daemon deadlock, PID 1 failure
where safely reproducible, OMAP watchdog reset, external-heartbeat loss, orderly
shutdown, and power cycling. Before motor power is connected, measure M1 output
during boot, reset, and shutdown with an oscilloscope or suitable logger.

Acceptance requires all of the following:

- lease expiry reaches the configured safe bridge command within one control
  period after its monotonic deadline;
- expired or prior-generation renewals never restore authority;
- SIGTERM reaches the safe command before process exit;
- SIGKILL/deadlock causes the independent circuit to remove motor power within
  its documented timeout;
- OMAP watchdog starvation resets the Blue within its configured tolerance;
- M1 voltage/current remain within the measured safe-off envelope throughout
  boot, reset, daemon absence, and orderly shutdown;
- no reset, restart, reconnection, or heartbeat resumption automatically clears
  a fault or arms output; and
- each test logs timestamps, configured timeouts, applied action, motor-power
  state, reset cause, and operator-observed result.

## 11. Simulation/hardware interoperability

### 11.1 Required adapters

| Adapter | Responsibility |
| --- | --- |
| `SimBackend` | Integrate the plant, emulate sensors, apply duty and faults |
| `BeagleBoneBackend` | Read ADC/eQEP/battery and command motor/standby through `librobotcontrol` |
| `ReplayBackend` | Emit recorded `RawSample` values using original timestamps or deterministic virtual time |
| `PythonControllerAdapter` | Present a Python controller through the common step contract |
| `NativeControllerAdapter` | Present the C++ controller to Python through the same contract |
| `TelemetrySink` | Consume records without blocking the real-time loop |

### 11.2 Supported workflows

```text
Python controller + SimBackend
    -> fastest initial algorithm work

C++ controller through Python binding + SimBackend
    -> software-in-the-loop parity before deployment

Python or C++ controller + ReplayBackend
    -> deterministic regression against recorded sensor streams

C++ controller daemon + BeagleBoneBackend
    -> deployed real-time controller
```

The Mac exposes one experiment interface with backend selection rather than
separate simulation and hardware programs:

```sh
pixi run experiment --backend sim \
  --config config/experiments/lqr_balance.yaml

pixi run experiment --backend blue \
  --host beaglebone-blue \
  --config config/experiments/lqr_balance.yaml

pixi run experiment --backend replay \
  --log results/run-001
```

The `blue` command configures and supervises a native daemon; it does not move
the feedback loop onto the Mac. All backends produce the same run manifest,
telemetry schema, metrics, and plots. Multiple simulations may run concurrently.
The Blue daemon holds an exclusive hardware-owner lock so only one physical
experiment can arm outputs at a time.

Controller configuration and calibration use the same schema in every mode.
Backend-only properties such as solver tolerance or ADC channel are separate so
that control-law behavior does not accidentally depend on the backend.

Characterization is also backend-independent. A motor-step, ADC sweep, free
decay, or encoder-direction experiment is an experiment module with declared
capabilities and bounds. The simulator can execute the same recipe against a
plant/sensor model; the Blue executes its bounded native representation. This
permits dry runs, expected-response tests, and log comparison before hardware
motion.

### 11.3 Parity tests

For a fixed sequence of `EstimatedState` inputs, the Python reference and native
controller must agree within declared numeric tolerances on action, mode, and
fault flags. Raw-sample replay additionally verifies calibration and estimator
parity. A recorded hardware stream should be runnable through old and new
controller versions to reveal behavioral changes before deployment. This is
tolerance-based behavioral parity, not a promise of bit-identical floating-point
results across languages, compilers, or processors.

Replay begins at a controller/estimator reset or from an explicit checkpoint
containing all filter, estimator, mode-machine, limiter, and watchdog state. A
replay record must preserve raw acquisition timestamp, control-release
timestamp, sequence gaps, missed-sample events, reset/arm/disarm transitions,
requested and actually applied bridge mode/duty, configuration hashes, numeric
precision, and native build/compiler identity. `dt_s` comes from recorded
control-release timing or deterministic virtual time selected in the manifest;
it is never reconstructed ambiguously from plot timestamps.

## 12. Logging, replay, and visualization

### 12.1 Common telemetry record

Each control iteration produces one record containing at least:

- monotonic timestamp, sequence number, and measured period;
- raw ADC count, raw encoder count, and battery voltage;
- calibrated/wrapped/unwrapped angles and estimated rates;
- requested, limited, and applied duty;
- simulated/estimated armature voltage, current, torque, and power;
- controller state, transition reason, safety flags, and deadline status;
- controller contributions (swing-up, pendulum, arm-position, damping);
- active disturbance/fault event IDs, requested waveform values, actual applied
  base/pendulum generalized torques, point force and application point, impulse,
  event-relative time, and random seed;
- disturbance-response metrics and pass/fail events as derived records; and
- plant truth fields when in simulation, clearly prefixed `truth_`.

### 12.2 Storage

Use a bounded single-producer/single-consumer ring buffer at the real-time
boundary. Its record layout, capacity, maximum drain outage, sequence counter,
and publication memory ordering must be specified and tested so consumers
cannot observe torn records. A lower-priority process drains it.

The initial canonical artifact is one versioned experiment bundle containing:

- `records.jsonl`, a deterministic field-explicit stream whose contract objects
  use their versioned wire encodings;
- `manifest.json`, containing schema version, configuration and calibration
  hashes, Git commit, controller/estimator identity, platform, build, random
  seed, timebase, and hashes of bundle members; and
- optional checkpoints needed to replay stateful processing.

This contract is implemented for both `sim` and `blue`. Formal schemas live in
`contracts/schemas/`; every telemetry record has a common backend/version/tick/
release-time envelope plus versioned wire encodings for the raw sample,
estimated state, requested action, and applied action. Backend-specific fields
extend that envelope without redefining replay semantics. Native Blue logging
first writes a never-overwritten JSONL file from a non-real-time drain thread;
the Python finalizer validates its terminal summary and wire fields, preserves
the exact bytes as `records.jsonl`, and creates the same hashed manifest used by
simulation.

Promote the record stream to typed `records.parquet` when log volume or analysis
performance justifies the PyArrow dependency; the manifest version and replay
tests must make that migration explicit. CSV and NPZ are generated exports,
never competing sources of truth. Mode
transitions, faults, reset/arm events, and log-loss intervals are protected
event records rather than ordinary telemetry that may disappear silently.

Never write files from the real-time control thread. Ring-buffer overflow is
reported with start/end sequence numbers and a loss counter, not allowed to
block motor control.

### 12.3 Standard plots and animation

`pixi run bundle-report --bundle ... --output ...` implements the first common
simulation/Blue report boundary. It verifies the configuration and exact record
hashes, decodes the shared wire contracts, and produces a machine-readable
summary plus full-run and actuation-event plots without modifying the bundle.

Every simulation/hardware run should be renderable by the same command into:

1. arm and pendulum angles with mode transitions;
2. angular rates;
3. raw and filtered ADC/count signals;
4. requested and applied duty/voltage;
5. estimated or simulated current and torque;
6. pendulum energy and target energy;
7. loop period, jitter, and missed deadlines;
8. safety flags; and
9. a top/side-view animation for simulation, optionally synchronized to
   hardware video by timestamps.

Plotting consumes log files rather than live controller objects. A live
dashboard is an optional view over the same telemetry schema.

The implemented swing-up animation follows that rule: it reads a completed
evaluation JSON bundle and renders the Furuta geometry alongside synchronized
pendulum energy, wrapped upright error, and applied duty. Rendering cannot
alter or rerun the controller trajectory.

### 12.4 Sinusoidal PWM frequency-response analysis

The host simulator provides a deterministic stepped-sine analysis around the
stable downward equilibrium. Every frequency starts from downward rest, applies
zero-mean signed DRIVE duty with a control-rate zero-order hold, discards a
configured transient interval, and fits

$$
y(t)=c_0+c_1t+a\sin(2\pi f t)+b\cos(2\pi f t)
$$

to arm and pendulum truth angles. The reported magnitude is
`sqrt(a^2+b^2)/A_duty`; phase is `atan2(b,a)` relative to absolute-time PWM
phase. The arm drift term is necessary because arm angle is a free rotary
coordinate. Residual RMS, maximum angles, and modeled current accompany every
point so nonlinearity or incomplete settling is visible rather than hidden by a
Bode plot.

The initial profile compares 0.5%, 1%, 2%, and 5% peak duty from 0.5 to 8 Hz,
with 0.02 Hz spacing around the resonant features. It uses a 200 Hz command
update, 4 kHz plant integration, 30 seconds of settling per case, and at least
12 measured cycles. Quantized encoder/ADC fundamental amplitudes, harmonics
two through five, and peak modeled current supplement the truth response.

The first 196-case run places the arm antiresonance at approximately 1.53 Hz.
Pendulum gain peaks at 2.04 Hz for 0.5--1% duty, 2.02 Hz for 2%, and 1.98 Hz for
5%, demonstrating mild amplitude dependence. Peak modeled current ranges from
9.2 mA at 0.5% to 91.6 mA at 5%. Although 0.5% produces about 17 ADC counts at
pendulum resonance, it is marginal or unobservable in the arm encoder across
much of the band. One to two percent is therefore the more useful simulation
identification range; 5% helps reveal nonlinearity. Near an antiresonance, phase
is intrinsically ill-conditioned because output magnitude approaches zero.

This calculation is a nonlinear time-domain describing function, not a global
linear transfer function. Its result depends on excitation amplitude and the
estimated plant, motor, damping, and supply parameters. The configuration is
not reusable as a hardware recipe: a later Phase 5 native experiment requires
independent duration, travel, current, temperature, cooldown, lease, and cutoff
limits before any sinusoidal motor excitation is permitted. Hardware amplitude
must be established progressively because static friction, backlash, PWM dead
zone, and electrical and sensor noise are not yet validated by this model.

### 12.5 Acceleration and rapid-reversal current envelope

A separate host analysis integrates the five-state vector

$$
\mathbf{x}=\begin{bmatrix}\theta&\alpha&\dot\theta&\dot\alpha&i\end{bmatrix}^T
$$

under averaged-PWM DRIVE voltage. Every case begins at downward rest and zero
current, holds positive duty for 0.5 s, then commands equal negative duty for
0.5 s. The instantaneous command change retains continuous current while
back-EMF from positive arm speed initially adds to the electrical stress of the
negative command. This targets normal aggressive maneuvering rather than a
locked-rotor fault.

Because winding inductance is not measured, the committed profile compares
0.5, 1, and 2 mH assumptions at 10%, 25%, 50%, 75%, and 100% duty. Across that
inductance range, current peaks vary little because each assumed electrical
time constant is short relative to the maneuver. At 1 mH the modeled
start/reversal peaks are 0.18/0.30 A at 10%, 0.45/0.74 A at 25%, 0.91/1.46 A at
50%, 1.36/2.18 A at 75%, and 1.82/2.85 A at 100%. Whole-case RMS current reaches
1.57 A at full duty. These figures were regenerated with the corrected 156 mm
arm geometry and recalculated lower-bound arm inertia.

The result projects that reversal, not the initial start, is the relevant
current-capacity case. Commands of 50% or more cross the Blue's approximate
1 A connector and 1.2 A average-driver reference levels in this model. The
3.2 A short-peak rating is not an allowable-duration specification and must not
be used as a software current limit.

This remains an envelope, not a realizable swing-up trajectory: high-duty
cases rotate the arm through multiple radians at high speed. The actual unit
allows unlimited rotation, so accumulated position is not itself a violation.
The model also omits PWM ripple, supply impedance/sag, thermal state, semiconductor drop,
gearbox efficiency, and detailed current recirculation. Its arm inertia,
friction, motor constants, and inductance are not fully characterized.
Therefore it supports controller duty/rate-limit design and prioritizes needed
measurements, but it does not authorize equivalent Blue commands.

### 12.6 Simulation-only energy swing-up slice

The first swing-up slice estimates pendulum-only energy

$$
E_p=\frac{1}{2}J_p\dot\alpha^2+m_pgl_p(1-\cos\alpha),
\qquad E_{up}=2m_pgl_p.
$$

It switches the pumping command opposite to
$\dot\alpha\cos\alpha$ under the project's documented Furuta signs, adds arm
position/velocity centering, and then applies magnitude and slew limits. Exact
downward rest receives a deterministic startup direction. Capture eligibility
requires simultaneous upright-angle and pendulum-rate bounds. Capture or
excessive arm rate latches STANDBY until reset. Absolute arm position is not a
condition because the mechanism permits unlimited rotation. There is no BALANCE
transition in this slice.

The current 15-case simulation compares 10%, 15%, 20%, 25%, and 35% duty with
arm position gains 0.2, 0.4, and 0.8, unlimited rotation, and the provisional
cyclic sensor. No case entered the configured 15-degree, 3 rad/s capture window
or reached target energy. With corrected geometry, the maximum was 0.788 times
target at 20% duty and arm gain 0.8, with 1.66 rad closest upright error and
0.39 A peak quasi-static
current. Higher duty performed worse under the current switching policy.

A separate sensitivity sweep moves and widens the gap and adds deterministic
four-count noise with 10 ms periodic slip-ring dropouts. A 0.3 rad side gap
caused one 20% case to exceed the 50 ms propagation interval and latch safe
output. Noise/dropout changes the corrected-geometry 25% case from 0.285 to
0.302 times target; the small increase is trajectory sensitivity, not evidence
that noise helps. An
upright-centered gap had little effect because the controller did not approach
upright closely. Earlier above-target results used the retired non-periodic
sensor branch and are superseded. Arm excursion remains telemetry, not a limit.

This negative result is retained: scalar energy acquisition alone does not
ensure capture-compatible angle, rate, and arm state. The next iteration must
improve phase/arm trajectory management and evaluate uncertainty before any
automatic balance handoff. Increasing duty alone is not an accepted remedy.

## 13. BeagleBone Blue hardware configuration

### 13.1 Proposed channel allocation

| Function | Blue resource | Library interface | Notes |
| --- | --- | --- | --- |
| Motor drive | Motor 1 (`M1`) | `rc_motor_init`, `rc_motor_set`, standby/brake/free-spin APIs | Signed normalized command; verify polarity at low duty |
| Base motor encoder | Encoder 1 (`E1`/eQEP0) | `rc_encoder_eqep_init`, `rc_encoder_eqep_read(1)` | Avoid the combined encoder API, whose PRU channel faults on the installed image |
| Pendulum potentiometer | `AIN0` | `rc_adc_init`, `rc_adc_read_raw(0)` | Absolute maximum 1.8 V |
| Motor supply measurement | onboard battery ADC | `rc_adc_batt()` | Used for logs and undervoltage policy |
| Emergency operator input | dedicated external cutoff plus optional MODE/PAUSE button | button API only for software request | Software button is not a substitute for power cutoff |

The installed librobotcontrol 1.0.5 API has been checked for these calls. Its
`rc_motor_init()` configures 25 kHz PWM, puts channels in free-spin, and releases
global standby; the backend must therefore request channel COAST and then
`rc_motor_standby(1)` immediately after initialization. Portable STANDBY repeats
that sequence, while COAST, BRAKE, and DRIVE release standby before calling
`rc_motor_free_spin(1)`, `rc_motor_brake(1)`, or `rc_motor_set(1,duty)`.
Every failed operation attempts global standby and reports backend failure.

The motor-disconnected scope executable validates this mapping with a fixed
5%/100 ms pulse before the production sensor-capable daemon exists. It uses
synthetic zero speed, requires an explicit open-connector assertion, and is
never authorized with a motor attached. Record `rc_version` with every hardware
dataset.

### 13.2 Blue connector pinouts

The ADC connector is a 6-pin JST-SH, 1.0 mm pitch:

| ADC pin | Signal | Use |
| ---: | --- | --- |
| 1 | GND | potentiometer low/reference |
| 2 | VDD_ADC, 1.8 V | potentiometer excitation, after verifying current capability |
| 3 | AIN0 | potentiometer wiper |
| 4 | AIN1 | unused |
| 5 | AIN2 | unused |
| 6 | AIN3 | unused |

Encoder `E1` is a 4-pin JST-SH, 1.0 mm pitch. The schematic lists its signals
in connector order as:

| E1 pin | Signal | Use |
| ---: | --- | --- |
| 1 | GND | encoder ground |
| 2 | 3.3 V | encoder power only if verified compatible |
| 3 | eQEP0 A | motor encoder A |
| 4 | eQEP0 B | motor encoder B |

Motor `M1` is a 2-pin JST-ZH, 1.5 mm pitch and carries the two H-bridge motor
outputs. Polarity is defined during low-duty characterization because reversing
both motor leads or swapping A/B changes the sign convention.

Before fabrication, verify pin 1 orientation against the actual board
silkscreen and continuity-test the cable. Commercial pre-crimped cable colors
are not a reliable pin designation.

### 13.3 Mapping to the mechanism connectors

The mechanism has separate physical interfaces:

| Mechanism interface | Signal | BeagleBone destination |
| --- | --- | --- |
| 3-pin pendulum sensor | potentiometer low | ADC pin 1, GND |
| 3-pin pendulum sensor | potentiometer excitation | ADC pin 2, 1.8 V |
| 3-pin pendulum sensor | wiper | ADC pin 3, AIN0 through proposed RC/protection |
| 6-pin motor assembly | motor lead 1 | M1 output 1 |
| 6-pin motor assembly | motor lead 2 | M1 output 2 |
| 6-pin motor assembly | encoder ground | E1 pin 1 |
| 6-pin motor assembly | encoder supply | E1 pin 2 only if operation at 3.3 V is verified |
| 6-pin motor assembly | encoder A | E1 pin 3 |
| 6-pin motor assembly | encoder B | E1 pin 4 |

The repository suggests the likely six-pin motor-family order below, but it is
not confirmed and may be mirrored by viewing direction:

1. motor negative;
2. encoder +5 V;
3. encoder A;
4. encoder B;
5. encoder ground;
6. motor positive.

Do not build an adapter from that ordering alone. Identify the motor winding by
resistance, identify ground/supply from the encoder PCB or documentation, and
observe A/B from a current-limited encoder supply while manually turning the
shaft.

## 14. Cable and adapter design

### 14.1 Cable-only implementation

The initial harness requires no PCB or custom-crimped contacts. Use
connector-to-bare-wire pigtails, join like signals, insulate every unused wire,
and provide strain relief. There are two harnesses:

```text
mechanism 6-pin motor/encoder connector
        +-- two motor conductors --------> Blue M1, 2-pin JST-ZH
        +-- GND, 3.3 V, encoder A and B --> Blue E1, 4-pin JST-SH

mechanism 3-pin pendulum-potentiometer connector
        +-- GND, 1.8 V and wiper --------> Blue ADC, 6-pin JST-SH
                                             pins 4-6 insulated and unused
```

Encoder A and B are two independent signals, but they are **not two separate
cables** at the Blue. Both signals, encoder power, and encoder ground occupy
the single four-position `E1` cable. Consequently, the mechanism's six-pin
cable fans out into two Blue cables (`M1` and `E1`), not three.

Do not cut the mechanism's original cable. Both mechanism cables end in female
receptacles, so each cable-only harness requires a **male** 3- or 6-position
XH-compatible pigtail. The repository identifies the connectors as JST-XH,
but verify the expected 2.50 mm pitch, keying, and cavity view on the hardware
before ordering. (Some compatible-product listings round the pitch to 2.54
mm.) JST-XH is primarily wire-to-board and has no standard genuine-JST
free-hanging male plug. The practical no-PCB solution is therefore a prewired
XH-compatible male-to-female extension cable: retain its male pigtail and
insulate or remove the unused female end. A second female XH pigtail will not
mate with the mechanism.

### 14.2 Required cable assemblies

| ID | Quantity | End at mechanism/Blue | Other end | Required conductors | Purpose |
| --- | ---: | --- | --- | ---: | --- |
| `CBL-MECH-6` | 1 | **Male** XH-compatible 6-position pigtail, expected 2.50 mm, confirmed to mate with the female mechanism connector | stripped pigtails | 6 | Breakout source for motor and encoder |
| `CBL-BLUE-M1` | 1 | JST-ZH 2-position receptacle, 1.50 mm, mates with Blue `M1` | stripped pigtails | 2 | H-bridge outputs to motor winding |
| `CBL-BLUE-E1` | 1 | JST-SH 4-position receptacle, 1.00 mm, mates with Blue `E1` | stripped pigtails | 4 | Encoder ground, 3.3 V, A, and B |
| `CBL-MECH-3` | 1 | **Male** XH-compatible 3-position pigtail, expected 2.50 mm, confirmed to mate with the female mechanism connector | stripped pigtails | 3 | Pendulum potentiometer breakout |
| `CBL-BLUE-ADC` | 1 | JST-SH 6-position receptacle, 1.00 mm, mates with Blue `ADC` | stripped pigtails | 6 | ADC ground, 1.8 V reference, and AIN0; cap pins 4-6 separately |

Recommended pre-terminated purchases are:

- the [BeagleBoard cable list](https://docs.beagleboard.org/boards/beaglebone/blue/accessories.html)
  lists the Renaissance Robotics JST Jumper Bundle and Conrad
  `BB-Blue-Kabelset`. Either bundle supplies the required Blue-side ZH and SH
  pigtails without contact crimping, if it is available;
- SparkFun [`PRT-10359`](https://www.sparkfun.com/jst-sh-jumper-4-wire-assembly-8.html),
  *JST SH Jumper 4 Wire Assembly - 8 in*, is a connector-to-bare-wire `E1`
  cable;
- SparkFun [`PRT-10361`](https://www.sparkfun.com/jst-sh-jumper-6-wire-assembly-8.html),
  *JST SH Jumper 6 Wire Assembly - 8 in*, is a connector-to-bare-wire ADC
  cable;
- BeagleBoard also lists HobbyKing `258000190-0` (four-wire SH), HobbyKing
  `258000192-0` (six-wire SH), Cables and Connectors `#4904` (four-wire SH),
  and `#49406` (six-wire SH) as alternatives;
- for each mechanism connector, buy a prewired 2.50/2.54 mm XH-compatible
  **male-to-female extension cable** in the required 3- or 6-position size.
  Cut it only if necessary and retain the male pigtail. Kits marketed as
  "XH2.54 male/female prewired extension cables" commonly include 2--6
  positions and eliminate contact crimping. These are third-party compatible
  products rather than genuine JST assemblies, so no universal manufacturer
  part number exists; check the listing photograph, position count, pitch,
  wire gauge, and delivered keying before use. The previously considered Abra
  `CON-JST-XH-3-F` and `CON-JST-XH-6-F` parts are female and therefore **will
  not mate** with this hardware; and
- if a prewired extension cannot be sourced, genuine JST `B3B-XH-A(LF)(SN)`
  and `B6B-XH-A(LF)(SN)` are the corresponding vertical male headers. They are
  a fallback only: solder and individually heat-shrink flexible leads to the
  pins, then enclose the rear of the header and provide strain relief. This
  avoids contact crimping but is less mechanically robust than a molded or
  prewired male pigtail.

Stock changes, so part numbers identify the cable geometry rather than a
guarantee of availability. The 2-pin ZH motor pigtail is included in the two
Blue cable kits above. If bought separately, specify a `ZHR-2`-compatible
receptacle with two pre-crimped 26--28 AWG leads; genuine JST contact
`SZH-002T-P0.5` accepts 26--28 AWG.

### 14.3 Point-to-point wiring

Wire by measured signal identity, not insulation color or the unverified
six-pin cavity order:

| From `CBL-MECH-6` | To | Join label |
| --- | --- | --- |
| verified motor lead 1 | `CBL-BLUE-M1`, M1 pin 1 | `MOTOR-1` |
| verified motor lead 2 | `CBL-BLUE-M1`, M1 pin 2 | `MOTOR-2` |
| verified encoder ground | `CBL-BLUE-E1`, E1 pin 1 | `ENC-GND` |
| verified encoder supply | `CBL-BLUE-E1`, E1 pin 2, 3.3 V | `ENC-3V3` |
| verified encoder A | `CBL-BLUE-E1`, E1 pin 3 | `ENC-A` |
| verified encoder B | `CBL-BLUE-E1`, E1 pin 4 | `ENC-B` |

| From `CBL-MECH-3` | To | Join label |
| --- | --- | --- |
| verified potentiometer low | `CBL-BLUE-ADC`, ADC pin 1 | `ADC-GND` |
| verified potentiometer excitation | `CBL-BLUE-ADC`, ADC pin 2, 1.8 V | `ADC-1V8` |
| verified potentiometer wiper | `CBL-BLUE-ADC`, ADC pin 3, AIN0 | `PEND-AIN0` |

Before connecting either harness to the Blue, use a meter to continuity-test
every row, check that no row is shorted to its neighbor, and confirm the
connector pin-1 view. Swap motor leads or A/B later in the hardware profile to
establish sign convention; never tie A and B together.

### 14.4 WAGO debug-junction option and wire-size limit

For leads within their specified wire range, use one independent two-conductor
splice per signal. Suitable WAGO geometries are
[`221-2411`](https://www.wago.com/global/installation-terminal-blocks-and-connectors/inline-splicing-connector-with-levers/p/221-2411)
(inline, two conductor) or
[`221-412`](https://www.wago.com/gb/installation-terminal-blocks-and-connectors/splicing-connector-with-levers/p/221-412)
(compact, two conductor). The two harnesses require nine isolated joins total:
six for the motor/encoder harness and three for the potentiometer harness. Buy
at least ten. `221-413` (three conductor) can provide a temporary test-point
branch, but it must not combine different signals.

This option has an important limitation. WAGO specifies `221-412` for
fine-stranded conductors down to 0.14 mm2/24 AWG. The BeagleBoard cable bundle
and SparkFun SH pigtails use 28 AWG wire, and JST-ZH itself normally uses
26--28 AWG. Those fine pigtails must **not** be inserted directly into a WAGO
221 merely because the lever closes. Use WAGO only where both actual leads meet
the selected part's published conductor range. Do not tin a stranded lead or
add an oversized ferrule to disguise an out-of-range conductor.

For the recommended 28 AWG Blue pigtails, make the nine joins as soldered
Western-union/lineman splices with adhesive-lined heat-shrink, or use
appropriately rated 28 AWG sealed butt/solder sleeves. This remains a purely
cable implementation and requires no individual connector crimping. To retain
easy reconfiguration, put WAGO junctions only on verified 24 AWG transition
leads, with the 28-to-24 AWG transitions made once using a splice explicitly
rated for that unequal range. Secure all junctions to a nonconductive plate so
motor movement cannot load the Blue connectors.

### 14.5 Encoder voltage compatibility

The original mapping powered the encoder at 5 V. BeagleBone inputs are 3.3 V
logic and must not receive 5 V. First test whether the encoder operates from
3.3 V. If it requires 5 V:

- determine whether its A/B outputs are open collector; if so, pull them up to
  3.3 V; or
- use a unidirectional 5 V-tolerant logic buffer/level shifter powered at
  3.3 V.

Do not use an automatic bidirectional I2C level shifter for high-speed encoder
signals without validating edge quality.

### 14.6 Potentiometer interface

Powering the 5 kohm potentiometer from 1.8 V draws about 0.36 mA. Confirm that
the Blue VDD_ADC pin is intended to supply this load. If not, use a quiet 1.8 V
buffer/reference with common analog ground. Never allow AIN0 above 1.8 V.

Select the RC cutoff after collecting raw stationary and moving data. It should
attenuate PWM/motor interference without adding unacceptable phase lag near the
balance bandwidth. Record actual component values in the hardware profile and
simulate the same time constant.

A cable-only first bring-up may omit the RC filter: connect the wiper directly
to AIN0, keep the analog cable short and separated from the motor pair, collect
noise data with motor PWM active, and select the filter afterward. If a filter
is required before a PCB exists, place the series resistor and shunt capacitor
in a short heat-shrunk inline module near the Blue ADC connector, expose no
component leads, and add strain relief. Record its measured values in the
hardware profile.

## 15. Existing STM32 control implementation

This section records analysis extracted from the rotary STM32 HAL reference
preserved on the `original-STM32` branch. It is not an idealized controller or
a maintained production target. The production `docs/BRINGUP.md` applies to
BeagleBone Blue.

### 15.1 Scheduling and I/O

- TIM1 invokes the control callback every 5 ms (200 Hz).
- TIM3 produces 10 kHz PWM with a 0 to 7199 compare range.
- TIM4 decodes the motor quadrature encoder.
- Each control interval reads the encoder and averages 15 back-to-back ADC
  conversions for the pendulum angle.
- The position loop runs every fifth control interval, nominally 40 Hz.

### 15.2 Pendulum balance PD

Let $a_k$ be the raw averaged pendulum ADC count and $a_0=3100$. The code uses

$$
e_{\alpha,k}=a_k-a_0,
$$

$$
\Delta e_{\alpha,k}=e_{\alpha,k}-e_{\alpha,k-1},
$$

$$
u_{bal,k}=-K_{p,\alpha}e_{\alpha,k}
          -K_{d,\alpha}\Delta e_{\alpha,k}.
$$

Default maintained gains are

$$
K_{p,\alpha}=50,\qquad K_{d,\alpha}=244.
$$

The derivative term is a sample difference, not radians/second. Consequently,
the numeric gain embeds the 5 ms sample time and ADC scale.

### 15.3 Arm position PD

Let $n_k$ be encoder count and $n_0$ the desired arm count. At the slower
position update, the code forms

$$
e_{\theta,k}=n_k-n_0,
$$

$$
\bar e_{\theta,k}=0.8\bar e_{\theta,k-1}+0.2e_{\theta,k},
$$

$$
\Delta\bar e_{\theta,k}=\bar e_{\theta,k}-
\bar e_{\theta,k-1},
$$

$$
u_{pos,k}=K_{p,\theta}\bar e_{\theta,k}
          +K_{d,\theta}\Delta\bar e_{\theta,k},
$$

with default values

$$
K_{p,\theta}=25,\qquad K_{d,\theta}=600.
$$

The combined balance command is

$$
u_k=u_{bal,k}-u_{pos,k}.
$$

Again, these gains operate on counts and sample differences, not SI state
variables.

### 15.4 Heuristic automatic swing-up

The maintained controller does not implement energy-based swing-up. It performs
a one-shot base-position maneuver:

- encoder startup reference is initialized near 10000 counts;
- target changes from 10000 to 10341 counts (about 118 degrees under the
  assumed 1040 counts/revolution);
- a position-form PD uses $K_P=90$, $K_D=180$, and zero integral gain;
- entry into an ADC window around upright is counted;
- initial capture gains change to $(30,150,15,500)$; and
- later balance gains return to $(50,244,25,600)$.

Capture and failure decisions use raw ADC windows and loop counters. This is a
hardware-specific scripted maneuver and should be retained only as a regression
controller, not treated as a model-derived swing-up design.

### 15.5 Limits and safety in the STM32 code

- nominal PWM clamp: 6900/7200, approximately 95.8 percent duty;
- balance cutoff: pendulum ADC more than 800 counts from center;
- high encoder-rate cutoff: more than 15 counts in 5 ms;
- original supply cutoff: value below 1110 in the code's centivolt-like scale,
  nominally 11.10 V; and
- motor output is now compile-time disabled by default for bring-up.

There is a confirmed saturation-order defect in both manual balance and the
automatic capture/balance branch: `Xianfu_Pwm()` is called before `Moto` is
assigned from the newly calculated balance and position terms. It therefore
clamps the previous iteration's command, after which the newly combined command
can be sent unclamped. A compatibility controller may reproduce this only behind
an explicit regression option. Production logic must combine all terms, apply
current-iteration saturation/slew/safety limits, and only then actuate.

Other legacy timing semantics that must not be copied into production are:

- `Turn_Off()` checks the prior iteration's voltage because voltage is refreshed
  later in the callback;
- the encoder-rate fault is checked after motor output, so one additional
  command is applied before stopping;
- timer/counter rollover is not handled by a wrap-safe encoder delta; and
- `success_count` is not reset on every departure from the capture window, so
  successful entries need not be consecutive.

The new pipeline acquires the current sample, computes wrap-safe deltas, checks
sensor validity and safety, requires a continuous capture dwell time, computes
control, applies final limits, and actuates in that order.

### 15.6 Archive variants

The archive contains register, standard-library, HAL, and a directory labeled
as an LQR rotary controller. Inspection of the labeled rotary LQR control file
still shows the same count-domain pendulum PD and arm-position PD form rather
than an explicit state-space $u=-Kx$ implementation. Therefore the new LQR must
be derived from the identified model; it must not claim inheritance from that
directory name.

## 16. Translation from STM32 to BeagleBone Blue

### 16.1 Scale comparison

| Property | STM32/original assumption | BeagleBone Blue design | Required adaptation |
| --- | --- | --- | --- |
| Motor bus | approximately 12 V | 6 to 8.4 V, 2S rail | Model measured bus every run; retune swing-up and balance |
| Motor driver | TB6612FNG channel B | TB6612FNG M1 | Same driver family, different supply/PCB/connectors |
| Motor command | integer compare, max 7200 | normalized signed duty | Standardize on $d\in[-1,1]$ |
| Pendulum ADC | 12-bit, 3.3 V | 12-bit, 1.8 V | Excite pot from ADC reference; recalibrate offset/gain |
| ADC processing | average 15 immediate samples | IIO ADC read plus explicit filter/estimator | Specify filter cutoff and latency |
| Base encoder | TIM4 x4 | E1 eQEP0 hardware decode | Verify count scale, sign, rollover, reset behavior |
| Main loop | 200 Hz ISR | 200 Hz native real-time thread initially | Measure jitter; retain timestamps |
| Position loop | 40 Hz | selectable, initially reproduce 40 Hz | Express gains in SI and account for rate |
| PWM | 10 kHz | library/configuration dependent | Record and verify actual PWM frequency |
| Undervoltage | approximately 11.1 V threshold | 2S threshold based on battery/load | Establish safe loaded cutoff experimentally |

### 16.2 Count-to-SI conversion

For the Blue implementation, using the measured working calibration,

$$
\theta = s_\theta\frac{2\pi}{1080}(n_\theta-n_{\theta,0}),
$$

and on the installed potentiometer's principal valid branch,

$$
\alpha = \operatorname{wrap}_{2\pi}\left[
\frac{\pi}{180}\frac{3926.5-n_\alpha}{11.7889}
\right].
$$

This equation is invalid inside the measured floating-wiper sector. The
measurement pipeline must reject implausible samples and unwrap each recovered
valid branch near the predicted continuous angle. The legacy README counts and
the code's `ZHONGZHI=3100` describe a different indexing/supply context and must
not replace the Blue calibration.

### 16.3 Converting sample-difference gains

For a physical derivative $K_d\dot e$, the legacy difference satisfies

$$
e_k-e_{k-1}\approx T_s\dot e.
$$

The old numeric derivative gain therefore combines sensor counts per radian and
$T_s$. It cannot be copied into an SI controller. First reproduce the old
behavior in a compatibility controller, then derive SI gains from the linear
model and tune them in simulation. State every derivative gain in units and
state the sample rate at which it applies.

### 16.4 Reduced voltage and authority

Ignoring driver loss, the original 95.8 percent command at 12 V corresponds to
about 11.5 V average. The Blue can provide at most about 8.0 V average at an
8.4 V fully charged bus under the same duty, and less as the battery discharges.
Back-EMF further reduces current and torque at speed. Therefore swing-up timing,
capture region, and all gains require revalidation. Scaling duty by a voltage
ratio alone is insufficient because duty saturates and the coupled dynamics are
nonlinear.

## 17. Control algorithms to implement and compare

Algorithms are registered modules selected by immutable configuration ID. A
module declares its supported modes, required state fields, parameters, reset
behavior, and numeric version. The mode manager composes modules rather than
embedding swing-up, capture, and balance into one untestable function. Every
production module supports deterministic reset and step operations with no
hardware access, allocation, wall-clock reads, or logging inside `step()`.

Implement controllers in this order:

1. **Open-loop characterization controller.** Bounded steps/chirps with no
   automatic swing-up, strict arm/current/time limits.
2. **STM32 compatibility controller.** Reproduce count-domain PD and heuristic
   swing-up in simulation for baseline comparison.
3. **SI-unit upright stabilizer.** Linearize the nonlinear electromechanical
   model around $\alpha=\pi$ and design LQR or pole-placement feedback over
   $[\theta,\tilde\alpha,\dot\theta,\dot\alpha]$, optionally including $i$.
4. **Energy-based swing-up.** Drive pendulum energy toward upright energy while
   centering the arm and respecting voltage/travel constraints.
5. **Hysteretic capture manager.** Enter balance only inside angle/rate/arm
   limits and leave it using a wider boundary to prevent mode chatter.
6. **State estimator.** Begin with filtered finite-difference velocities; add a
   nonlinear observer/EKF only after sensor/model residuals justify it.
7. **Optional robust/MPC experiments.** Only after the classical controller is
   understood, repeatable, and safe.

Characterization controllers are first-class modules, including disabled
output, fixed bounded pulse, step sequence, chirp, coast/brake comparison, and
manual-motion acquisition. They pass through the same safety supervisor and
output limiter as balance controllers. This allows motor, encoder, ADC, and
coupled tests in any validated combination without adding one-off hardware
paths.

### 17.1 LQR upright stabilizer

#### 17.1.1 Scope and equilibrium

LQR is the primary proposed controller for stabilization near upright. It is a
local controller, not a global swing-up law. Its design model must be generated
from the same characterized nonlinear plant used by the simulator.

For arm reference $\theta_r$, the nominal equilibrium is

$$
\theta=\theta_r,\qquad \alpha=\pi,\qquad
\dot\theta=\dot\alpha=0,\qquad i=0,\qquad V_a=0.
$$

Define shortest-path upright and arm errors as

$$
\tilde\theta=\operatorname{wrap}_{2\pi}(\theta-\theta_r),
\qquad
\tilde\alpha=\operatorname{wrap}_{2\pi}(\alpha-\pi).
$$

If the physical arm has a restricted travel interval rather than unrestricted
rotation, $\tilde\theta$ is the signed error within that interval and must not
wrap across a hard stop.

The initial four-state controller uses

$$
\mathbf x_4=
\begin{bmatrix}
\tilde\theta & \tilde\alpha & \dot\theta & \dot\alpha
\end{bmatrix}^{T}
$$

and the quasi-static motor model. The optional five-state design uses

$$
\mathbf x_5=
\begin{bmatrix}
\tilde\theta & \tilde\alpha & \dot\theta & \dot\alpha & i
\end{bmatrix}^{T}
$$

with motor inductance. Because the hardware has no onboard current measurement,
the five-state version requires an observable current estimate and demonstrated
benefit over the four-state design. It is not the default merely because the
simulator knows true current.

#### 17.1.2 Linearization

Write the selected nonlinear plant as

$$
\dot{\mathbf x}=\mathbf f(\mathbf x,V_a).
$$

Linearize at the upright equilibrium:

$$
\delta\dot{\mathbf x}=\mathbf A_c\delta\mathbf x+
\mathbf B_c\delta V_a,
$$

$$
\mathbf A_c=\left.\frac{\partial\mathbf f}{\partial\mathbf x}
\right|_{\mathbf x^*,V_a^*},
\qquad
\mathbf B_c=\left.\frac{\partial\mathbf f}{\partial V_a}
\right|_{\mathbf x^*,V_a^*}.
$$

Generate these Jacobians analytically, with automatic differentiation, or with
carefully scaled central finite differences. Whichever method is used, compare
it against a second independent method and commit the equilibrium residual,
perturbation sizes, state ordering, units, and resulting matrices with the
plant profile. Required checks are:

$$
\|\mathbf f(\mathbf x^*,V_a^*)\|\le\epsilon_{eq},
$$

agreement between nonlinear small-perturbation trajectories and the linear
model, and the expected open-loop unstable upright mode. A sign error that makes
the simulated upright open-loop stable invalidates the design.

#### 17.1.3 Discrete design model

Design the deployed controller at its actual interval, initially
$T_s=0.005$ s. Use an exact zero-order-hold discretization:

$$
\mathbf A_d=e^{\mathbf A_cT_s},
\qquad
\mathbf B_d=\int_0^{T_s}e^{\mathbf A_c\tau}\mathbf B_c\,d\tau.
$$

`scipy.signal.cont2discrete` or the equivalent augmented-matrix exponential may
calculate these matrices. Do not obtain discrete gains by copying continuous
gains or by inserting sample differences into a continuous formula.

Verify controllability before solving LQR:

$$
\operatorname{rank}
\begin{bmatrix}
\mathbf B_d & \mathbf A_d\mathbf B_d & \cdots &
\mathbf A_d^{n-1}\mathbf B_d
\end{bmatrix}=n.
$$

For the estimator, define the actual measured output matrix for arm and
pendulum angles and verify observability or detectability. The simulator's true
velocities or current must never be included as hardware measurements.

#### 17.1.4 Cost function and gain calculation

The infinite-horizon discrete LQR minimizes

$$
J=\sum_{k=0}^{\infty}
\left(\mathbf x_k^T\mathbf Q\mathbf x_k+
R V_{a,k}^{2}\right),
$$

subject to

$$
\mathbf x_{k+1}=\mathbf A_d\mathbf x_k+mathbf B_dV_{a,k}.
$$

$\mathbf Q\succeq0$ penalizes physical state errors and the scalar $R>0$
penalizes voltage. Begin with transparent, unit-normalized weights using
Bryson's rule:

$$
Q_{jj}=\frac{w_j}{x_{j,allowed}^2},
\qquad
R=\frac{w_u}{V_{allowed}^2}.
$$

Here the allowed values are documented engineering scales, not arbitrary tuning
numbers: arm excursion, upright error, angular rates, optional current, and
available motor voltage. Dimensionless multipliers $w_j$ and $w_u$ express the
relative design preference. Every gain set records $Q$, $R$, units, plant hash,
$T_s$, state order, and software version.

Solve the discrete algebraic Riccati equation

$$
\mathbf P=\mathbf A_d^T\mathbf P\mathbf A_d-
\mathbf A_d^T\mathbf P\mathbf B_d
\left(R+\mathbf B_d^T\mathbf P\mathbf B_d\right)^{-1}
\mathbf B_d^T\mathbf P\mathbf A_d+\mathbf Q
$$

and calculate

$$
\mathbf K=\left(R+\mathbf B_d^T\mathbf P\mathbf B_d\right)^{-1}
\mathbf B_d^T\mathbf P\mathbf A_d.
$$

The unconstrained local law is

$$
V_{req,k}=-\mathbf K\hat{\mathbf x}_k.
$$

Use `python-control.dlqr` for the reference calculation and compare its result
against an independent DARE solution. Verify that every eigenvalue of
$\mathbf A_d-\mathbf B_d\mathbf K$ lies strictly inside the unit circle with a
declared robustness margin.

#### 17.1.5 Voltage request, duty, and saturation

LQR should be designed in volts because motor torque depends on voltage and
back-EMF. The output limiter converts requested voltage to duty using the
current measured bus voltage and the characterized driver model:

$$
d_{ff}=\operatorname{clip}\left(\frac{V_{req}}{V_{bus}},-d_{max},d_{max}\right),
$$

with driver-drop compensation added only after identification. The portable
`Action` still carries signed duty, while telemetry records $V_{req}$, measured
$V_{bus}$, unconstrained duty, limited duty, and the reason for every limit.
If bus-voltage measurement is invalid, arming or continued balance is governed
by the safety policy rather than a nominal-voltage substitution.

The powered hybrid implementation now realizes this conversion at the shared
final limiter. Existing controller outputs are interpreted at the characterized
7.4 V design bus and converted as
$d_{physical}=d_{design}(7.4/V_{bus})$ before the independent physical duty and
slew caps. The attempted/applied telemetry therefore records physical duty.
The nonlinear estimator predicts with that same physical duty and measured bus
voltage. This placement normalizes swing-up, capture braking, and balance
without allowing any individual control law to bypass the final limits.

Powered BALANCE telemetry additionally exposes the observer's four canonical
states and the corresponding signed voltage terms separately. It records both
unconstrained and locally clipped linear voltage plus the signed moving-Coulomb
offset. This decomposition is diagnostic only and permits oscillation spectra
and saturation to be attributed to a feedback term without reconstructing the
controller from differentiated sensor output.

Classical LQR does not enforce voltage, current, arm-travel, or velocity
constraints. The output limiter therefore applies, in order:

1. state and sensor validity checks;
2. state-dependent safety envelope;
3. requested-voltage limit;
4. modeled current/torque and measured hardware-current limit when available;
5. duty limit and slew limit; and
6. final bridge-mode selection.

Saturation changes the closed-loop system and may invalidate the local LQR
prediction. Estimate the practical region of attraction with nonlinear
simulation, parameter sweeps, delay/noise injection, and explicit saturation.
Do not describe an initial condition as recoverable merely because the
unsaturated linear model converges.

#### 17.1.6 Arm reference and optional integral action

The arm-angle term in $\mathbf x$ normally centers the arm without an integrator.
Constant friction, wiring torque, or model bias may leave a steady offset. Add
integral action only after measuring such an offset. An augmented state is

$$
\xi_{k+1}=\xi_k+T_s\tilde\theta_k,
\qquad
\mathbf x_{aug}=\begin{bmatrix}\mathbf x^T&\xi\end{bmatrix}^T.
$$

Recheck controllability, redesign LQR on the augmented system, clamp/freeze the
integrator during saturation and non-BALANCE modes, and reset or initialize it
for a bumpless capture. Do not append an integral term to an existing LQR gain
without redesign and anti-windup behavior.

#### 17.1.7 State estimation

The first estimator uses calibrated angles and timestamp-aware, filtered
finite-difference rates. Its bandwidth and delay are represented in simulation.
The controller consumes the estimate, never true simulation state.

If this is insufficient, design a discrete observer or Kalman filter from the
same $(\mathbf A_d,\mathbf C_d)$ model. Establish observability/detectability,
derive process and measurement covariances from residuals and stationary sensor
data, and handle angular innovations with shortest-path errors. Validate
estimator convergence and delay separately from controller stability. A
five-state observer may estimate current, but without current sensing its error
must be checked against external characterization measurements.

The first implemented estimator uses an exact-time one-pole update with an
8 Hz provisional cutoff. At each valid timestamp interval $\Delta t$, its
coefficient is $a=\exp(-2\pi f_c\Delta t)$ and the filtered rate is
$\hat\omega_k=a\hat\omega_{k-1}+(1-a)\Delta q/\Delta t$. Positions remain
quantized. Pendulum dead-zone propagation uses the filtered rate for at most
50 ms, and recovery differentiates across the complete outage interval before
filtering. Reset invalidates both rates until a second observation arrives;
duplicate or reversed timestamps are rejected. The cutoff is a simulation
tuning assumption pending measured stationary-noise and constant-speed data.

#### 17.1.7.1 Initial implemented design and nominal result

For the current `initial_estimate` plant, central linearization and exact 5 ms
ZOH discretization produce the following rounded model. State order is arm
error, upright error, arm rate, and pendulum rate; input is volts:

```text
Ac = [[0, 0,       1,       0],
      [0, 0,       0,       1],
      [0, 69.7631, -7.0699, -0.1208],
      [0,181.5462, -9.0131, -0.3144]]
Bc = [[0], [0], [28.6297], [36.4989]]
Ad = [[1, 0.000862,  0.004913,  0],
      [0, 1.002256, -0.000111,  0.005000],
      [0, 0.342713,  0.965268,  0.000268],
      [0, 0.899938, -0.044277,  1.000698]]
Bd = [[0.000354], [0.000451], [0.140646], [0.179302]]
```

Those matrices and gains were the initial-model baseline. The active design now
loads `config/plant/restrained_decay_v1.yaml`; its generated, machine-readable
matrices, gains, eigenvalues, ranks, and observer correction are frozen in
`config/design_reports/upright_lqr_observer_characterized_v1.json`. For this
profile the open-loop unstable pole is approximately `+12.484 1/s`, and
controllability and position-output observability both have rank four. With
`Q=diag(4, 131.32, 0.04, 0.16)` and `R=1/3.7^2`, the characterized gain is
`K=[-6.18089, 57.44116, -3.49896, 4.45773] V/state-unit`.

The nonlinear validation plant retains the measured `0.00044 N m` pendulum
Coulomb-friction torque. Gain design deliberately sets that term to zero only
while calculating the upright Jacobian. Differentiating the regularized
`tanh(omega / omega_epsilon)` law at zero would otherwise introduce artificial
viscous damping proportional to `tau_c / omega_epsilon`, making the gain depend
on the numerical smoothing velocity rather than measured plant behavior. The
generated artifact records this as `omit-coulomb-retain-viscous`.

The versioned nominal evaluation is
`config/balance/upright_lqr_nominal.yaml`. It explicitly selects the
characterized plant profile and uses the full nonlinear plant,
quantized sensors, filtered rates, 40% duty, and 20 duty/s slew. Positive
initial offsets of 1, 2, 5, 10, and 15 degrees all remain inside the local
controller and settle in the nominal model. The 15-degree case peaks at about
0.97 A modeled current, 6.0 rad/s arm speed, and 0.71 rad arm excursion. These
are provisional simulation results, not a characterized robustness or hardware
safety claim. The sensitivity sweep below probes selected assumptions but does
not replace characterized uncertainty bounds or hardware validation.

The first robustness sweep is versioned in
`config/balance/upright_lqr_robustness.yaml`. It runs the unchanged nominal gain
at -15, -5, +5, and +15 degrees. A case passes only when it does not abort,
settles under the nominal error/rate definition, and remains below the 1 A
modeled-current diagnostic threshold. Results from the provisional model are:

| Perturbation | Passing offsets | Principal observation |
|---|---:|---|
| Nominal, arm inertia ±20%, mass +15%, damping 0.5--2x | 4/4 | All signed offsets settle |
| Pendulum inertia -20% | 0/4 | Persistent error/oscillation; no abort |
| Pendulum inertia +20% | 2/4 | The ±15 degree cases leave the local region |
| Pendulum mass -15% | 2/4 | All settle, but two exceed the 1 A diagnostic threshold |
| Weak drive, 6.5 V bus | 2/4 | The ±15 degree cases leave the local region |
| Deterministic ±4-count ADC noise | 0/4 | Persistent error/oscillation |
| Two-sample dropout once per second | 4/4 | Bounded propagation bridges this assumed fault |
| One 5 ms observation-delay tick | 0/4 | Persistent error/oscillation |
| Two 5 ms observation-delay ticks | 0/4 | ±15 degree cases abort; modeled current exceeds 1 A |
| Initial rates (+0.5, -0.5) rad/s | 3/4 | -15 degree case aborts and exceeds 1 A |
| Combined adverse assumptions | 2/4 | Both ±15 degree cases abort |

This rejects the nominal 15-degree simulation as a robust capture claim. It
also shows that improving/tuning estimation and explicitly designing for delay
are prerequisites for native or hardware balance work. The one-at-a-time bounds
are sensitivity assumptions rather than statistical confidence intervals.
Continuous scheduler jitter and time-localized external torque injection are not
yet supported by the simulator and remain explicit sweep gaps.

#### 17.1.7.2 Position observer comparison

The second estimator slice implements a steady-state discrete observer around
the same upright model. It predicts with the prior slew-limited motor voltage
and corrects using only quantized arm and pendulum positions. It does not consume
finite-difference velocity fields. Arm-reference and pendulum innovations use
shortest-path angular errors, and the controller rejects a runtime interval that
does not match the observer's 5 ms design period.

The versioned provisional covariance tuning is in
`config/balance/upright_observer.yaml`. Its velocity process covariance remains
larger than its position process covariance to admit unmodeled acceleration,
but was reduced after an actuator-activity sweep. Measurement covariance was
increased to avoid reacting aggressively to individual ADC codes. These remain
engineering assumptions, not measured noise distributions. The resulting
measurement-correction gain is:

```text
K = [-6.18719, 57.79176, -3.50774, 4.48921]
L = [[ 0.08818, -0.02801],
     [-0.00542,  0.18964],
     [ 0.75692, -0.12995],
     [-0.32402,  3.62278]]
```

Independent `python-control.dlqe` and SciPy DARE calculations agree after
accounting for predictor-versus-corrector gain convention. The observer error
eigenvalue magnitudes are below 0.938. The displayed gain and results were
regenerated after correcting the arm radius from 135 to 156 mm and the arm
inertia lower bound from 0.00071 to 0.001073 kg m². Repeating all 64 robustness
cases with the redesigned LQR gives these results (the filtered-derivative
column is retained as historical comparison evidence):

| Perturbation | Filtered derivative | Position observer |
|---|---:|---:|
| Nominal | 4/4 | 4/4 |
| Pendulum inertia -20% | 0/4 | 4/4 |
| Pendulum inertia +20% | 2/4 | 4/4 |
| Pendulum mass -15% | 2/4 | 4/4 |
| Deterministic ±4-count ADC noise | 0/4 | 4/4 |
| One 5 ms observation-delay tick | 0/4 | 4/4 |
| Two 5 ms observation-delay ticks | 0/4 | 2/4 |
| Combined adverse assumptions | 2/4 | 2/4 |

Actuator activity is measured over the final two seconds using RMS modeled
current, RMS sample-to-sample duty change, reversals across a 2% duty deadband,
and duty-saturation fraction. The provisional acceptance limits are 0.075 A,
0.03 duty/sample, 40 reversals/s, and 1% saturation, in addition to settling,
no abort, and less than 1 A peak modeled current. In the four-count-noise case,
tuning reduced RMS current from 0.251 A to about 0.045 A and RMS duty change
from 0.091 to 0.018. Reversal rate remains about 34/s, making sensor
characterization and hardware-safe authority limits important follow-up work.

Every ±5 degree observer case passes all current criteria, including the
combined-adverse case. This establishes a conservative *simulated* ±5 degree
region for the stated assumptions. It does not establish hardware readiness:
covariance, activity limits, and parameter bounds remain provisional,
continuous timing jitter is absent, and ±15 degree robustness still fails under
weak drive, some 10 ms delay/capture-rate cases, and the combined case.
Overall, 57 of the 64 corrected-geometry observer cases pass. The seven failures
are both ±15 degree weak-drive cases, both ±15 degree two-tick-delay cases, the
-15 degree capture-rate case, and both ±15 degree combined-adverse cases.

The deployable implementation is
`controller/native/core/include/pidpendulum/balance_controller.hpp`. It uses
fixed-size C++ arrays and performs no allocation, hardware access, clock reads,
logging, or exceptions in the control step. The host-only binding constructs it
from the same designed matrices used by Python. A 500-sample replay compares
the complete observer state, requested voltage, limited duty, bridge mode, and
abort latch after every release with absolute tolerances at floating-point
roundoff scale. Native lifecycle/reset and invalid-position behavior also have
direct C++ tests. The balance evaluation and animation paths accept
`controller_implementation="native"` or `--controller native`, respectively,
so the same nonlinear scenarios and visualizations can exercise compiled C++.
Long closed-loop trajectories are compared by the same acceptance metrics
because roundoff may cross a quantization threshold; fixed-input replay remains
the sample-exact parity authority. This establishes control-law parity, not
hardware readiness: the Blue daemon does not yet select this controller or
connect it to motor I/O.

Any versioned robustness case can be rendered with `pixi run
balance-animation`. A `.gif` output provides fixed playback; `.html` produces a
self-contained interactive player with play/pause, forward/reverse stepping, a
seek slider, loop selection, and playback-speed controls. After seeking, the
mechanism label reports the exact simulation time of the selected frame. Both
formats rerun the same case implementation and show the three-dimensional
mechanism synchronized with true upright error, applied duty, and modeled
current. Plant truth is used only for visualization and metrics; it does not
enter the estimator or controller. Balance, swing-up, and hybrid animations use
one shared mechanism renderer with the 156 mm arm, 135 mm pendulum, 170 mm
support, 63 mm base plate, and faint arm/pendulum motion-plane disks. A geometry
change therefore cannot affect only one animation family. For example:

```sh
pixi run balance-animation \
  --nominal-config config/balance/upright_lqr_nominal.yaml \
  --robustness-config config/balance/upright_lqr_robustness.yaml \
  --observer-config config/balance/upright_observer.yaml \
  --controller native \
  --case nominal --offset-deg 15 \
  --output build/balance-animations/nominal-plus15.html
```

Native rendering requires the host extension built by `pixi run build-host`.

Omit `--observer-config` to render the filtered-derivative baseline. Telemetry
cursor annotations display exact upright error, duty, current, and shared time.
The noisy animation still makes residual reversals visible even after satisfying
the new quantitative activity gates; "settled" alone is not an actuator-quality
claim.

#### 17.1.8 Predictive capture boundary

`python/pidpendulum/predictive_capture.py` is a pure simulation-only command
search. It owns no lifecycle state and cannot select hardware. The optimizer
copies the effective-inertia candidate plant, rolls a fixed hold/reversal duty
library over a 200 ms horizon, normalizes terminal angle and both rates by the
candidate LQR handoff box, and returns one slew-reachable first action. Its
separation from the hybrid manager is intentional: recorded-state replay and
deadline benchmarking must pass before CAPTURE can delegate actuator intent to
it. The current feasibility slice does not pass the measured-entry recovery
gate and remains unintegrated.

Offline trajectory design uses the separate
`capture_trajectory_optimization.py` tool. Differential evolution is allowed
to run far outside the real-time budget and scores the best three-release dwell
window rather than an arbitrary terminal time. Its JSON result records solver
status, evaluation count, bounded duty targets, best time, and predicted state.
These trajectories establish reachability and provide policy-design examples;
they are never consumed by the runtime.

The same tool can optimize one common trajectory against a fixed plant
ensemble. Hard admission-set violation dominates the smooth centering cost, so
the optimizer cannot report a favorable near miss instead of a valid release.
Nominal and +/-10% pendulum-inertia members all reached the capture box for both
measured directions. This is an offline robust-reachability result only: solver
generation exhaustion is reported separately, and neither its target sequence
nor any generated artifact is executable by the Blue runtime.

`capture_policy.py` evaluates a compact inverse-distance trajectory library.
Its feature vector contains periodic pendulum angle, arm displacement from the
latched capture origin, and both rates. This memoryless representation
generalizes from 1.04 to nominal 1.10 entries, but it cannot distinguish two
plant inertias at the same instantaneous state. Conflicting expert labels from
separately optimized inertia cases degrade held-out behavior. Model-uncertainty
coverage must therefore use a common robust objective or an explicitly
qualified history feature; merely appending trajectories is not valid policy
training. Training on common robust trajectories also failed one untouched
1.10-energy holdout for neighbor counts from 1 through 9. A common open-loop
solution therefore does not remove partial observability from a memoryless
feedback policy. The next controller boundary must expose either a short
state/action history or a bounded online predictive solve before integration is
reconsidered.

The optional history mode is retained solely to reproduce a rejected
simulation experiment. It appends prior duty and finite differences of both
rates over a fixed delay; it does not estimate or publish inertia. Sweeps from
25 through 200 ms failed to preserve both energy holdouts, even though lookup
time stayed far below one control release on the development Mac. Runtime
integration must not treat `history_ticks` as a qualified controller option.

`PredictiveCaptureEnsembleOptimizer` is the next bounded-search experiment. It
evaluates each reachable hold/reversal candidate on nominal and +/-10%
pendulum-inertia models and selects the minimum worst-member terminal cost.
Closed-loop measured-entry replay recovered only four of six cases and required
about 17 ms per Python decision. A dominant hard-set terminal penalty recovered
only one because the 200 ms horizon cannot see capture from most entries. The
class and evaluation harness preserve this negative result, but the hybrid
manager does not instantiate them. A longer structured beam search or learned
terminal value must pass recovery and timing gates before a native port.

#### 17.1.9 Capture, exit, and bumpless transfer

LQR is enabled only after all entry conditions remain true for a configured
dwell interval:

$$
|\tilde\alpha|<\alpha_{enter},\quad
|\dot\alpha|<\omega_{\alpha,enter},\quad
|\tilde\theta|<\theta_{enter},\quad
|\dot\theta|<\omega_{\theta,enter},
$$

with valid sensors, bus voltage, timing, watchdog, and predicted/measured current.
Exit thresholds are wider than entry thresholds to provide hysteresis. Exceeding
a hard safety threshold faults immediately; exceeding a softer capture boundary
returns to the explicitly defined swing-up or coast behavior.

At handover, initialize estimator and integral state consistently. Compare the
swing-up command and first LQR request. Use an immediate switch only when the
command discontinuity is within its validated limit; otherwise use a short,
bounded bumpless blend that has itself passed nonlinear stability testing.

#### 17.1.9 Added weights and gain sets

Each characterized added-mass configuration changes $m_p$, $l_p$, $J_p$, the
linearized matrices, and therefore $\mathbf K$. The initial implementation
generates and validates a separate immutable gain set for every approved mass
profile. A common robust gain is preferable only if nonlinear uncertainty
sweeps demonstrate the required margins across all profiles. Do not interpolate
gain matrices until stability of the scheduled closed loop has been analyzed,
including the behavior if the configured weight does not match the hardware.

#### 17.1.10 LQR verification artifacts and acceptance

Every generated gain set must produce a machine-readable design report with:

- plant, calibration, and added-mass profile hashes;
- state order, units, equilibrium, $T_s$, and input definition;
- $\mathbf A_c$, $\mathbf B_c$, $\mathbf A_d$, and $\mathbf B_d$;
- controllability and observability/detectability results;
- $\mathbf Q$, $R$, $\mathbf P$, and $\mathbf K$;
- open- and closed-loop eigenvalues;
- linearization and independent-solver comparison residuals;
- predicted local response and nonlinear saturated response;
- estimator configuration and delay;
- capture/exit thresholds and tested region of attraction; and
- peak voltage, duty, current, arm excursion, rates, settling time, and RMS upright
  error across nominal and uncertainty scenarios.

The gain is deployable only if the report meets the versioned numeric acceptance
profile, replay parity passes for Python and C++, and the bounded hardware tests
in [Verification plan](#19-verification-plan) pass. Simulation success alone
does not authorize increased motor authority.

### 17.2 Energy-based swing-up

For energy swing-up, compute mechanical pendulum energy consistently with the
chosen model. A simplified diagnostic is

$$
E_p=\frac{1}{2}J_p\dot\alpha^2+m_pgl_p(1-\cos\alpha),
$$

whose upright target is $E^*=2m_pgl_p$. The actual swing-up law must account for
arm centering and input constraints; its sign must be verified from the defined
coordinates rather than copied from another project.

#### 17.2.1 Provisional hybrid simulation

`config/hybrid/hybrid_nominal.yaml` defines the first complete simulation-only
downward-rest trajectory. It explicitly selects the characterized restrained-
decay plant for nonlinear swing-up/capture truth, upright gain design, and
animation geometry. Coulomb friction remains active in nonlinear motion but is
omitted from the upright Jacobian as described above. It preserves the earlier `EnergySwingUpController`
and no-capture sweep as a baseline; the new behavior lives in the separate
`CaptureAwareSwingUpController` and `SwingUpBalanceController` so results do not
silently change meaning.

The capture-aware law uses signed energy error. Farther than 30 degrees from
upright it targets $3.0E^*$, an empirical compensation for coupled arm motion
and modeled losses that was selected because the physical-energy target stalled
below upright in this model. Inside 30 degrees it returns to $E^*$, allowing the
same law to remove excess energy before capture. This multiplier is provisional
simulation tuning, not a measured plant parameter or a general control result.
The nominal limits are 40% duty and 10 duty/s slew. A deterministic
motion-quality sweep selected energy gain 0.4, startup duty 0.06, zero arm-
position gain, and arm-velocity gain 0.005. The sweep ranks accepted captures by
pendulum/arm angular span, peak speeds, saturation fraction, and capture time;
it is reproducible through `config/hybrid_tuning/hybrid_tuning.yaml` and the
`pixi run hybrid-tuning` task. These weights are engineering ranking criteria,
not identified physical parameters.

`pixi run hybrid-diagnostics` provides the corresponding energy-transfer
experiment. It writes full reconstructed controller traces, summary JSON, and a
comparison plot under `build/hybrid-diagnostics`. The hybrid path now selects a
nonlinear extended-Kalman-style estimator. It predicts the complete Furuta state
from the previously applied motor action, corrects arm position continuously,
corrects pendulum position whenever ADC data is valid, and qualifies prediction
through the gap using covariance rather than a fixed timer. Its process noise,
measurement noise, and 0.35 rad pendulum standard-deviation bound are engineering
assumptions pending physical characterization.

Gap reversal regressions cover a passive model-driven turnaround plus externally
forced reversals from both electrical-gap edges, 2/5/10 samples into the gap,
and entry rates of 3.0 and 3.5 rad/s. Hardware-like floating counts are presented
as successful ADC reads so the innovation gate, rather than simulator truth,
must reject them. Every case either recovers within the bounded post-reentry
window or clears validity, returns below 0.05 rad final angle error, recovers the
velocity sign, and preserves its initialized revolution branch. The final
qualification is deliberately branch-relative: a single-turn potentiometer
cannot determine absolute revolution number at estimator startup.

The estimator also exists as an allocation-free, fixed-size C++ runtime
component in `controller/native/core`. It implements the same nonlinear RK4
prediction, numerical transition Jacobian, covariance propagation, scalar
Joseph-form corrections, branch selection, innovation gate, and uncertainty
qualification as the Python reference. Host parity tests compare every state
and covariance element through a forced reversal in the electrical gap and
through changing positive/negative DRIVE actions. The runtime reports an action
to the estimator only after the backend successfully applies it; if a primary
apply fails, only a successfully applied STANDBY fallback is reported. This
prevents a rejected motor command from contaminating the next prediction.

The first physical sensor-only ARM run sampled 600 releases over three seconds
with the mechanism stationary. Native and Python replay made identical
innovation decisions, including four rejected ADC readings. Cross-platform
maximum differences were 0.000046 rad in position, 0.014 rad/s in velocity,
and 0.0046 in covariance. These are inside the reviewed physical-replay bounds
and demonstrate functional ARM parity without motor initialization. The next
qualification capture must exercise manual gap traversals and reversals; the
stationary run validates deployment and replay plumbing, not dynamic estimator
accuracy through the gap.

The subsequent 30-second manual-motion capture covered the full 0--4095 ADC
range and contained 59 adjacent jumps greater than 1,000 counts. Continuous
hand torque is absent from the predictor, so the native gate rejected 4,267 of
6,000 ADC corrections. Initial replay appeared to differ on 11 gate decisions,
but diagnosis found that the capture executable passed a fixed 5 ms interval
while Python correctly derived measured intervals from acquisition timestamps.
Replaying both with the nominal interval produced identical decisions and only
3.1 microrad/0.000021 rad/s maximum numeric differences. The executable now
passes measured timestamp deltas, as required by the estimator interface.
The trace remains an adversarial gate case rather than an accuracy reference;
physical accuracy qualification should use free motion after release or another
independently measured trajectory rather than continuously forced hand motion.

Prediction validity is now explicitly bounded across sustained inconsistent
measurements. Twenty consecutive rejected pendulum observations (100 ms at the
nominal rate) clear pendulum position/rate validity even if covariance alone
remains small. Reacquisition requires six consecutive mutually consistent ADC
samples, excludes the outer 256 codes at both rails, and limits adjacent decoded
motion to 0.15 rad. On success it resets pendulum position and finite-difference
rate, removes cross-covariance involving those two states, and restores their
measurement/initial rate variance. These thresholds are provisional safety
policy, not identified sensor statistics; free-motion data must validate them.

A corrected audible-release capture then recorded a passive release from the
measured 9-o'clock code near 2855. Over 30 seconds it covered ADC 0--4095, moved
the arm encoder from -116 to +19 counts through mechanical coupling, and reached
an estimated 16.6 rad/s pendulum rate. ARM/Python replay agreed within
2.2e-10 rad, 8.8e-9 rad/s, and 2.3e-9 covariance. The 133 rejected corrections
formed 60 bursts; the longest was 19 samples (95 ms), immediately below the
20-sample invalidation threshold, so this run did not exercise reacquisition.
Accepted post-correction angle residual was 0.00032 rad median, 0.0036 rad p99,
and 0.0077 rad maximum. This validates timing/parity and bounded prediction for
this release, but not absolute estimator accuracy because no independent angle
reference was recorded.

The first deliberate reacquisition test invalidated twice, but the provisional
64-count rail guard allowed recovery at ADC 4030 and 68, immediately adjacent
to its boundary and too close to the observed gap. Replay with a 256-count guard
delayed recovery to ADC 3836 and kept the later continuously forced sequence
invalid. The default guard is therefore 256 counts (about 22.5 degrees of ADC
span at each endpoint). It affects only recovery after invalidation; ordinary
innovation-gated tracking can still use measurements throughout the track.

The correction gate is rate-adaptive because coupled-model error grows during
fast swing-up: `min(0.40, 0.15 + 0.015 * abs(alpha_dot))` radians, combined with
the covariance-derived gate by taking the larger value. This admits coherent
central-track evidence seen in powered replay without admitting the much larger
electrical-gap artifacts.

The 256-count confirmation run passed the intended fail-closed sequence.
Pendulum validity cleared during sustained gap rejection, remained invalid for
300 ms, and reacquired at ADC 3819, which is 276 counts from the upper rail and
outside the exclusion. Three subsequent 30 ms invalid intervals occurred while
the pendulum was moved toward its hold position because covariance temporarily
exceeded its limit; each recovered after consistent measurements. Across 3,000
samples, ARM/Python replay retained identical decisions with maximum differences
of 2.7e-10 rad and 3.3e-8 rad/s.

The estimator is now composed into a separate supervised sensor-only daemon.
It uses the same absolute scheduler, command mailbox, short supervisor lease,
mode manager, safety supervisor, IPC server, fixed-capacity log queue, and safe
shutdown path as the dry-run runtime. Its live backend owns E1/AI0/battery only,
its controller always requests STANDBY, its limiter has zero authority, and its
backend rejects every action except zero-duty STANDBY. Symbol inspection on Blue
confirms the executable has no `rc_motor` reference.

Hardware lifecycle testing covered DISARMED, CONFIGURE, START with persistent
renewals, STOP, restart without renewals, latched `supervisor_expired`, RESET,
and SHUTDOWN. Full STATUS telemetry reported raw and four-state estimates while
armed. Replay of the complete 6,481-record diagnostic log found 327 armed
samples across three lease segments, 8.2e-9 maximum state difference, no dropped
records, and no motor-intent violation. The final telemetry-complete run logged
87 armed samples in one segment with 2.45e-9 maximum difference and again zero
non-STANDBY intent.

The next composition adds the real M1 backend without adding motor authority.
`DisabledController`, a zero-duty/zero-slew limiter, normal mode authorization,
and backend validation all independently preserve STANDBY. M1 initialization
forces channel COAST followed by global STANDBY; every exit path forces STANDBY
again before library cleanup. Host doubles verify that an armed release cannot
call duty or release standby through this composition.

On Blue, 100 battery-unpowered disarmed releases validated initialization and
cleanup. The powered lifecycle reported an 8.04 V battery and valid estimator
state, completed STOP, restart, supervisor-expiry fault, RESET, and SHUTDOWN,
and produced no motion. Replay found 229 armed samples across two lease segments,
2.33e-9 maximum Mac/Blue state difference, no dropped log records, and zero
requested/applied action outside zero-duty STANDBY.

With this estimator, neither 35% nor 40% loses pendulum validity in the modeled
gap. The 35% case reaches nearly twice upright energy but remains in continuous
rotation for more than 20 turns without satisfying the low-rate capture window.
The retuned 40% case captures after a 0.879-revolution span, peaks at 26.27
rad/s, and never reaches its duty limit. Thus the remaining difference is a
controller trajectory/capture phenomenon rather than simulated sensor timeout
or demonstrated motor-authority threshold.

The supervisor owns transitions rather than either child controller:

```text
SWING_UP -> CAPTURE -> BALANCE
     ^          |
     +----------+  capture boundary lost before dwell completes

BALANCE -> FAULT  observer/LQR abort (latched until explicit reset)
```

CAPTURE begins only within 15 degrees of upright, 1 rad/s pendulum rate, and
5 rad/s arm rate. It requests STANDBY for three consecutive 5 ms releases before
resetting and enabling the balance controller. Wider exit limits of 20 degrees,
1.5 rad/s, and 7 rad/s provide hysteresis; losing them during the dwell resets
the swing-up child and returns to SWING_UP. Missing rate validity prevents entry,
although the initial positions-only estimator sample is permitted to warm up in
SWING_UP. A balance abort enters latched FAULT rather than attempting another
automatic capture.

From nominal downward rest, the characterized model first enters CAPTURE at
about 3.170 s and BALANCE at about 3.180 s, remains in BALANCE through 15 s,
and ends with approximately $3.85\times10^{-3}$ rad upright error. Peak modeled
current is about 0.779 A. The swing-up controller now has a configured 27 rad/s
pendulum-rate limit. Crossing that limit commands STANDBY and latches the hybrid
supervisor in FAULT. The nominal trajectory peaks at 26.27 rad/s in plant truth;
its largest true rate while the simulated ADC is invalid in the cyclic dead zone
is 24.75 rad/s. Before capture, the pendulum spans 0.879 revolution and the arm
spans 0.310 revolution; the
previous tuning spanned about 11 and 2.19 revolutions respectively. Both the
Python reference composition and the complete native C++ energy-shaper,
mode-supervisor, and observer/LQR composition meet the versioned nominal
acceptance test.

The first fixed-controller hybrid robustness sweep is versioned in
`config/hybrid_robustness/hybrid_robustness.yaml`. It perturbs plant, drive,
sensor, delay, and release assumptions without redesigning the nominal
controller. With the retuned characterized nonlinear model, the native hybrid
implementation and the 27 rad/s swing-up guard accept 9 of 17 cases:

| Case group | Accepted | Result |
|---|---:|---|
| Nominal, arm inertia ±20% | 1/3 | Nominal passes; low aborts on speed; high never captures |
| Pendulum inertia ±20% | 0/2 | Low aborts on speed; high never captures |
| Pendulum mass ±15% | 1/2 | Low passes; high aborts on estimated speed |
| Friction 0.5×/2× | 2/2 | Both enter and remain in BALANCE |
| Weak drive, 6.5 V bus | 0/1 | Aborts on speed before capture |
| Noise, wide dead zone, dropout | 2/3 | Wide dead zone and dropout pass; noise aborts on speed |
| Observation delay 5/10 ms | 1/2 | 5 ms aborts on speed; 10 ms passes this deterministic case |
| Release-state disturbance | 1/1 | BALANCE |
| Combined adverse assumptions | 1/1 | BALANCE at 6.77 s in this deterministic case |

This is sensitivity analysis, not a probability-of-success statement. The
wide-dead-zone case is close to the one-degree final-error gate: the complete
native trajectory ends at 0.0121 rad and passes, while the prior mixed
Python-swing/native-balance trajectory ended at 0.0220 rad and failed. Their
peak and transition metrics agree closely, so this changed classification is
floating-point trajectory sensitivity, not evidence of greater physical
robustness.

The
guard uses the controller's estimated pendulum rate, so a case can cross the
configured boundary even when its peak plant-truth rate is slightly below
27 rad/s. Cases which cross it now terminate in an explicit latched FAULT rather
than continuing an unqualified high-speed trajectory. Rates at or above
30 rad/s remain outside the cyclic ADC decoder's qualified range.

The energy shaper and hybrid mode supervisor now also exist as allocation-free
C++ in `swing_up_controller.hpp`. Native unit tests cover signed pumping, exact
speed-bound aborts, capture dwell, balance handoff, capture loss, missing rate
validity, and sticky FAULT. A 500-sample fixed-state replay compares the native
energy law with its Python reference, and the ordinary nominal nonlinear
simulation uses the complete native composition rather than only its balance
child.

This makes the controller deployable code, but it does not authorize a powered
swing-up: the only Blue daemon that selects it is the sensor-only shadow target
described below. Motor-capable Blue targets continue to select
`DisabledController` or bounded characterization controllers. Independently,
the Blue runtime configures 27 rad/s as a native safety-supervisor boundary.
That check runs after controller evaluation and before the output
limiter/backend, substitutes STANDBY at either signed boundary, latches a
distinct `limit_exceeded` fault, and requires an explicit safe reset.

The first deployment composition is therefore a sensor-only shadow daemon, not
a motor runtime. It evaluates the complete native hybrid controller from live
E1/AI0 estimator state and records requested action and mode. A dedicated final
`StandbyOutputLimiter` always substitutes zero-duty STANDBY, the executable has
no `rc_motor` symbol, and its sensor-only backend independently rejects any
other applied action. Replay of 418 armed Blue samples through the identical
fixed native profile on the Mac produced zero duty or mode differences and zero
applied-authority violations. The shadow run qualifies deterministic wiring of
estimator-to-controller intent; a stationary mechanism cannot exercise the
simulated swing-up/capture trajectory.

A subsequent explicitly bounded powered candidate composes the same native
hybrid controller and estimator with the real M1 backend. Its separately
versioned first-test profile limits swing-up to 20% duty, balance to 40%, the
armed interval to 9 seconds, and estimated pendulum rate to 27 rad/s. The first
physical run produced 0.97 seconds of controlled oscillation before a
`sensor_invalid` shutdown. The fault exposed a cyclic-state representation
error: near the ADC electrical gap, a valid decoded angle can differ from the
model prediction by an integer revolution even though the two physical angles
are close. Innovation gating must therefore use
`wrapped_error(measurement, prediction)`, while the estimator correction adds
that local angular error to its continuous state. Direct subtraction is not a
valid innovation for this circular measurement.

Replaying all 195 physical samples through the corrected native estimator
produces no invalid samples or reacquisition and preserves a valid prediction
through the observed wrap. Native and Python implementations use the same
wrapped rule, and a regression fixture reproduces the adjacent-branch case.
The powered result remains a first diagnostic run, not evidence that the
simulated capture trajectory has been achieved.

The next same-authority run continued farther into the electrical endpoint
region and showed a distinct issue. Rail-band measurements with large
innovations were correctly refused as corrections, but incorrectly counted as
20 consecutive contradictions, although a floating wiper provides no such
evidence. Endpoint measurements now have asymmetric admission: a plausible
measurement may correct the state, while an implausible one becomes
prediction-only and does not consume the consecutive-rejection budget.
Implausible central-track measurements retain the fail-closed counter. This is
necessary to preserve both physical-gap propagation and simulated unmodeled
reversal recovery; suppressing every endpoint measurement caused persistent
state error in the latter. Corrected replay keeps all 216 powered samples valid
with one completed wrap and a maximum central-track rejection burst of one.

A later powered reversal remained entirely on the high-end branch but revealed
the next model boundary: the real pendulum slowed while prediction accelerated,
so the first central-track samples were already about 0.48 rad apart. Waiting
for 20 central contradictions before ordinary reacquisition is safe but makes
the controller unavailable exactly when leaving the electrical gap. The
estimator therefore has a proactive endpoint-reanchor path. Six consecutive
bounded steps must move at least 32 ADC counts away from one rail, imply no more
than 15 rad/s, and remain within 0.5 rad of prediction. Only then are pendulum
position and rate reset from the measured sequence with cross-covariance
cleared. Exact physical-log replay performs one such reanchor and keeps all 108
armed samples valid. Native/Python parity and unmodeled-reversal tests retain
the ordinary 20-sample central-track invalidation behavior.

With this estimator, the unchanged 20% physical candidate completed all 1,800
armed releases without a fault or skipped release. Three endpoint reanchors
kept prediction valid; the longest rejection burst was five samples. However,
the hybrid supervisor remained in SWING_UP for all nine seconds and pendulum
excursion saturated near plus/minus 1.53 rad from downward rather than reaching
the upright capture region. The nominal simulated 20% capture is therefore not
reproduced by the characterized hardware. Subsequent work must compare logged
command/phase/energy timing against replay and refine plant or drive assumptions
before treating increased duty as the primary remedy.

Turning-amplitude sensitivity identifies a provisional effective-drive scale
near 0.35 when the simulated bus is set to 8.0 V. This does not mean motor
torque constant is 35% of its SI estimate: the scalar also absorbs gearbox
efficiency, gearbox friction/backlash, driver behavior, and remaining coupled
plant error. It does expose an architectural omission already declared by the
motor model: reduction ratio multiplies torque ideally, with no gearbox loss.
The candidate reproduces measured peak pendulum rate closely but overpredicts
arm rate, so it must remain an uncertainty case rather than replacing nominal
parameters.

Exact logged-input replay provides a stronger falsification test than matching
turning amplitudes. Driving the nonlinear model with every measured duty and
battery sample could not predict the held-out final 30% using effective torque
plus arm/pendulum friction scales. Pendulum holdout RMSE exceeded 1 rad and the
final displacement had the wrong magnitude. Consequently, the scalar
efficiency candidate is useful only for conservative sensitivity analysis. It
must not be installed as the nominal motor model or used alone to extrapolate a
capture duty.

Controller authority and energy gain are separate. Under the 0.35 candidate,
raising only the duty ceiling above roughly 40% does not cause capture because
the 0.4-gain energy law does not request the extra authority. Raising gain to
0.6 produces capture attempts but violates the present closed-loop envelope in
the tested cases. Future tuning must therefore sweep effective drive, energy
gain, duty, capture thresholds, and rate guards jointly; a scalar duty increase
is neither a model correction nor a demonstrated safe swing-up strategy.

The
release-rate case is only an impulse-like initial condition. Time-localized
external torque, continuous scheduler jitter, repeated capture attempts,
temperature, bus sag, and current regulation remain absent, so the result does
not establish a safe physical envelope. Reproduce it with:

```sh
pixi run build-host
pixi run hybrid-robustness \
  --config config/hybrid/hybrid_nominal.yaml \
  --observer-config config/balance/upright_observer.yaml \
  --robustness-config config/hybrid_robustness/hybrid_robustness.yaml \
  --controller native \
  --output build/hybrid-robustness
```

The self-contained interactive artifact can be generated after building the
host binding:

```sh
pixi run build-host
pixi run hybrid-animation \
  --config config/hybrid/hybrid_nominal.yaml \
  --observer-config config/balance/upright_observer.yaml \
  --controller native \
  --output build/hybrid-swing-up/native-hybrid-nominal.html
```

It synchronizes a 3D mechanism with upright error, controller mode, duty, and
modeled current. Plant truth is used for rendering and acceptance metrics only,
not controller feedback. HTML provides pause, step, seek, loop, and speed
controls; GIF output is fixed playback.

## 18. Configuration and proposed repository layout

```text
contracts/
  native/                 fixed-layout C++ RawSample/State/Action/Telemetry
  python/                 Python representations and conversion helpers
  tests/                  layout, serialization, units, and parity tests

controller/
  native/core/            estimator, mode, safety, limiter interfaces
  native/algorithms/      manual, compatibility, LQR, swing-up modules
  python/reference/       readable reference implementations
  python/bindings/        pybind11 exposure of production C++ modules
  design/                 linearization, gain design, independent validation
  tests/                  algorithm, transition, limiter, and parity tests

python/pidpendulum/simulator/
  plant.py                coupled electromechanical state derivative
  mechanics.py            Furuta mass matrix and energy
  motor.py                full and quasi-static motor/driver models
  sensors.py              ADC/encoder/timing emulation
  disturbances.py         scheduled forces, torques, impulses, and fault routing
  backend.py              SimBackend
  scenarios.py            disturbances and faults
  runner.py               deterministic multirate scheduler
  visualization.py        standard plots and animation

hardware/beaglebone_blue/
  io/                     ADC, encoder, motor, battery adapters
  backend.cpp             composed librobotcontrol backend
  daemon.cpp              200 Hz runtime, safety, controller, and IPC
  ipc/                    non-real-time command and telemetry service
  systemd/                eventual service definitions

experiments/
  motor/                  pulse, step, chirp, coast/brake recipes
  encoder/                direction, count scale, rollover, rate tests
  pendulum_adc/           sweep, calibration, noise, and rail tests
  coupled/                free decay, friction, and model-validation tests

python/pidpendulum/
  experiment.py           common sim/blue/replay command-line entry point
  remote.py               Mac-to-Blue deployment and supervision
  replay.py               canonical log replay
  logging.py              run manifests and telemetry conversion
  plotting.py             shared reports and comparison plots

config/
  plant/
    initial_estimate.yaml
    characterized_unit_001.yaml
  controller/
    lqr_unit_001_nominal.yaml
  design_reports/         generated, immutable LQR design artifacts
  scenarios/
    schema.json
    recoverable_tap.yaml
    unrecoverable_tap.yaml
  experiments/            backend-independent experiment manifests
  calibration/

results/                  ignored run directories and generated reports
tools/
  remote_control_loop_demo.sh

apps/                     staged executable vertical slices and diagnostics
tests/                    cross-component scenario and acceptance tests
```

Configuration files include a schema version, units, provenance, uncertainty,
and validity status. Controller configuration references a plant/calibration
profile by immutable ID or content hash. Backend-independent experiment files
select estimator, controller, characterization recipe, limits, and required
capabilities. Backend-specific configuration selects only transport, solver, or
physical channel details.

The native contracts are authoritative for deployed fields and semantics.
Python conversion/parity tests prevent a second independent interpretation from
drifting. The control-plane protocol may remain human-readable while evolving,
because it runs outside the real-time loop; tick telemetry and logs require an
explicit version, units, endianness, numeric precision, and compatibility test.

### 18.1 Minimum viable vertical slice

Avoid making high-fidelity features prerequisites for the first useful result.
The initial executable slice consists of:

1. reduced Furuta mechanics with point-mass added weights;
2. a measured or estimated quasi-static motor/back-EMF map;
3. mode-correct DRIVE/BRAKE/COAST behavior with fixed bus voltage;
4. ADC and encoder quantization at a 5 ms controller interval;
5. the raw-sample, estimator, controller, backend, and canonical-log contracts;
6. a Python STM32-compatibility controller and an SI upright controller; and
7. deterministic base/pendulum torque pulses and generalized impulses with
   response metrics; and
8. energy, sign, replay, saturation, disturbance, and fault-state regression
   tests.

Full inductive current dynamics, battery SOC/thermal models, Stribeck friction,
EKF, MPC, detailed animation, and a full rigid-weight inertia model are promoted
only when measurements, residuals, or a stated experiment require them. The
native safety/I/O daemon is not optional for powered closed-loop balancing.

## 19. Verification plan

### 19.1 Phase A: model and simulator verification

1. Measure all accessible geometry and mass properties, including each added
   weight configuration.
2. Implement the common contracts, configuration schema, and deterministic
   scheduler.
3. Implement motor-only electrical tests: stall current, free acceleration,
   back-EMF/no-load speed, voltage reversal, and full-versus-quasi-static
   comparison.
4. Implement mechanical dynamics without motor/friction; pass energy and
   integration-convergence tests.
5. Add motor coupling and verify power flow: electrical input, copper/driver
   loss, mechanical work, and stored energy.
6. Add friction, driver saturation, battery sag, encoder, ADC, RC filtering,
   quantization, delay, and faults one at a time.
7. Implement the versioned disturbance engine. Verify torque waveforms and
   point-force Jacobians, prove impulse response is independent of integrator
   step, and verify deterministic seeded replay.
8. Add recoverable, near-boundary, boundary-crossing, and deliberately
   unrecoverable disturbance scenarios with numeric response criteria.
9. Compare equations and trajectories against at least one independent
   published/repository Furuta implementation using matched parameters.
10. Reproduce the STM32 compatibility controller and document its simulated
   behavior at 12 V and at the Blue's 6 to 8.4 V.
11. Design and verify an upright SI controller near equilibrium.
12. Add energy swing-up and hysteretic capture.
13. Run parameter sweeps/Monte Carlo tests over mass, COM, inertia, friction,
    supply voltage, sensor offsets, delay, and noise.
14. Freeze regression scenarios and expected metrics before hardware motion.

Acceptance metrics include no numerical instability, declared energy residual,
no limit violation, successful capture percentage across the declared parameter
envelope, settling time, RMS angle error, peak duty/current, arm excursion,
disturbance recovery time, saturation duration, and deadline budget. Before
each phase, a versioned acceptance profile must replace
placeholders with numeric pass/fail limits and their basis. Before powered
motion it must at least define angular speed/acceleration, pulse duration, current/fuse,
driver and winding temperature, battery voltage, ADC-valid range, encoder-rate,
loop jitter, WCET, missed-deadline count, and fault-response time. A test cannot
pass merely because its trace "looks reasonable."

### 19.2 Phase B: unpowered hardware and interface verification

1. Photograph and label every connector orientation.
2. Continuity-test the original 3-pin and 6-pin assemblies; do not trust the
   proposed vendor order without confirmation.
3. Verify ADC cable ground, 1.8 V, and wiper range before connecting AIN0.
4. Verify encoder operation at 3.3 V; otherwise install and test the level
   shifter before connecting E1.
5. Install the selected BeagleBoard image and record OS/kernel/library versions.
6. Run `rc_test_adc` with the motor disconnected and calibrate pendulum down,
   upright, direction, multi-revolution mapping, electrical dead zone,
   slip-ring artifacts, noise, and repeatability.
7. Run the encoder test while turning the arm by hand; establish direction,
   counts/revolution, maximum observed rate, and reset behavior.
8. Measure control-loop and ADC latency/jitter with motor output disabled.
9. Validate logging and replay by feeding a hand-moved hardware log through
   the native controller via its Python binding and via the Blue runtime.
10. Verify installed `librobotcontrol` motor-zero semantics and PWM frequency,
    encoder counter width/rollover, ADC latency, VDD_ADC source capability,
    encoder output type, daemon privileges, and boot/reset output states.
11. Install and bench-test the independent watchdog/motor-power disconnect,
    including loss of heartbeat and a deliberately killed daemon.

### 19.3 Phase C: restrained motor characterization

1. Remove or mechanically secure the pendulum arm and provide an accessible
   hardware power cutoff.
2. Use a fused/current-limited 2S source and external current measurement.
3. Drive all powered tests through the native bounded characterization daemon;
   Python may schedule experiments but does not directly own the motor output.
4. Verify M1 direction with very small, time-limited duty pulses.
5. Measure bus voltage, current, encoder speed, and coast/brake response over a
   conservative duty set; allow cooling between tests.
6. Fit $R_m$, $K_e/K_t$, effective inertia, viscous/Coulomb friction, driver
   loss, gearbox efficiency, and supply resistance with uncertainty bounds.
7. Repeat sufficient tests in both directions to identify asymmetry and
   backlash.
8. Update the characterized plant profile and rerun all simulation regressions.

Do not perform a prolonged physical stall to measure current. Estimate
resistance with safe low-energy methods and enforce a short pulse/current limit.

### 19.4 Phase D: coupled mechanism characterization

1. Reinstall the pendulum with no added mass.
2. With the motor disabled, record free pendulum decay to identify pendulum
   damping and sensor behavior.
3. Apply very small bounded arm motions far from upright and compare measured
   coupling against simulation.
4. Fit uncertain mechanical parameters using complete logged trajectories,
   withholding separate runs for validation.
5. Repeat with each intended added mass and verify the mass/COM/inertia formulas.
6. Reject or revise the model if residuals are structured rather than random.

### 19.5 Phase E: controlled hardware bring-up

1. Deploy only the characterized native backend and safety state machine, with
   balance disabled.
2. Validate every fault path: stale sample, missed deadline, ADC rail/dead zone,
   encoder jump/rollover, overspeed, undervoltage, supervisor loss, SIGTERM, and
   process crash.
3. Link the parity-tested C++ estimator/controller into the native daemon and
   repeat all disabled-output and bounded-output tests. Python remains the
   supervisor, visualizer, and experiment coordinator.
4. Test the upright stabilizer while an operator manually holds/releases near
   upright, using reduced duty and a wide safety area.
5. Compare measured/logged response with the corresponding simulation and
   update the model before increasing authority.
6. Tune stabilization conservatively, one change per logged run.
7. Test low-energy swing-up motions without capture.
8. Enable capture only after the angle/rate entry conditions have been measured.
9. Progress from no added mass to heavier configurations, rerunning simulation
   envelopes and safety limits for each.

## 20. Safety requirements

- Provide a physical motor-power cutoff reachable without entering the arm's
  swept volume.
- Before autonomous or balancing operation, provide an independent hardware
  watchdog that removes motor power or forces a safe hardware disable unless a
  valid heartbeat is received. A normally-safe external relay/load switch or a
  small safety MCU may implement it. It must not depend on the Linux process it
  supervises, and its timeout, boot state, reset state, wiring failure behavior,
  and recovery procedure must be bench-tested.
- Mechanically establish and configure a safe arm envelope before automated
  movement.
- Use eye protection and keep personnel clear of the pendulum and added weight.
- Positively retain added masses; record their safe maximum speed.
- Command the configured state-dependent safe mode after boot, reset, exception,
  timeout, invalid sensor, or missed deadline. Verify that the independent
  watchdog disables motor power after process freeze or exit, since crashed
  software cannot issue STANDBY itself.
- Require an explicit arm operation after calibration and self-test.
- Enforce final duty saturation and slew limits after all controller terms are
  combined.
- Treat the Blue's approximately 1 A motor connector and 1.2 A continuous
  driver rating as hardware constraints, even though the TB6612FNG short peak
  rating is higher.
- Never infer safe hardware current from PWM duty alone; back-EMF, stall,
  battery voltage, and winding resistance determine current.
- Fuse or independently limit motor current below the safe continuous rating of
  the actual connector and wiring. Retain external current sensing if practical;
  simulation-derived current is diagnostic, not protective.
- Never use successful simulation as the sole basis for enabling full motor
  authority.

## 21. External references

- [S2ins MG513 DC 12 V motor/encoder family listing](https://s2ins.com/product/dc-gear-motor-encoder-hall-260ppr-37mm-549rpm-mg513-dc12v-shaft-6mm-pid/)
  reports the family voltage, 20:1 reduction, speed, current, torque, shaft,
  encoder-voltage, and encoder-resolution specifications used as initial priors.
- [Published MG513P20 performance table](https://drpress.org/ojs/index.php/ajst/article/download/18585/18123/21334)
  independently reproduces the motor-family speed, current, torque, and power
  values. It is a secondary source rather than a manufacturer datasheet.

- [BeagleBone Blue board documentation](https://www.beagleboard.org/boards/beaglebone-blue)
  describes the integrated motor, encoder, ADC, PRU, and power resources.
- [BeagleBone Blue FAQ](https://docs.beagleboard.org/boards/beaglebone/blue/faq.html)
  specifies the 6 to 8.4 V typical motor range and motor/connector current
  limits.
- [BeagleBone Blue schematic](https://github.com/beagleboard/beaglebone-blue/blob/master/BeagleBone_Blue_sch.pdf)
  is the authority for connector signals and board routing.
- [Robot Control Library](https://docs.beagleboard.org/projects/librobotcontrol/index.html)
  provides the native Blue ADC, motor, eQEP, PRU, filter, timing, and process
  APIs.
- [Python Control Systems Library](https://python-control.readthedocs.io/en/latest/)
  provides nonlinear/linear system analysis, LQR, estimation, and response
  tools suitable for the design layer.
- [Cazzolato and Prime, *On the Dynamics of the Furuta Pendulum*](https://onlinelibrary.wiley.com/doi/10.1155/2011/528341)
  is the primary independent dynamics and coupled motor reference.
- [dim-sous/Furuta-Pendulum](https://github.com/dim-sous/Furuta-Pendulum)
  is an MIT-licensed Python/CasADi reference with nonlinear dynamics, energy
  checks, quantized sensing, swing-up, stabilization, estimation, and plotting.
  It explicitly models the motor as a torque source, so its actuator model is
  insufficient by itself for this project.
- [Sinchan-Dutta/furuta-pendulum](https://github.com/Sinchan-Dutta/furuta-pendulum)
  is a useful implementation reference for full and quasi-static DC motor
  models, back-EMF, current, nonlinear Furuta dynamics, EKF, and constrained
  control. Its parameters are not this hardware's parameters, and code reuse
  requires a separate license review.
