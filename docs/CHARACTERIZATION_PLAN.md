# Characterization and calibration plan

Status: authoritative measurement ledger and test checklist. Values marked
`estimated` or `pending` must not be promoted to hardware limits or
characterized profiles. Detailed implementation rationale remains in the
[architecture](SIMULATOR_AND_CONTROLLER_ARCHITECTURE.md), while physical setup
and execution gates remain in the [bring-up guide](BRINGUP.md).

## Table of contents

- [1. Recording rules](#1-recording-rules)
- [2. Confirmed mechanism topology](#2-confirmed-mechanism-topology)
- [3. Existing mechanical measurements](#3-existing-mechanical-measurements)
- [4. Pendulum angle sensor characterization](#4-pendulum-angle-sensor-characterization)
- [5. Arm encoder characterization](#5-arm-encoder-characterization)
- [6. Motor, driver, and supply characterization](#6-motor-driver-and-supply-characterization)
- [7. Coupled mechanical characterization](#7-coupled-mechanical-characterization)
- [8. Timing and runtime characterization](#8-timing-and-runtime-characterization)
- [9. Safety and fault-response characterization](#9-safety-and-fault-response-characterization)
- [10. Required artifacts and promotion gate](#10-required-artifacts-and-promotion-gate)

## 1. Recording rules

Every executed test receives a stable test ID and a new, never-overwritten
result directory. Its manifest must record:

- date, repository commit, test ID, and configuration hashes;
- anonymous hardware-unit and instrument identifiers without personal data;
- OS, kernel, `librobotcontrol`, firmware, and native binary versions;
- connection diagram, supply voltage/current limit, fuse, and bridge mode;
- raw samples with monotonic timestamps and commanded/applied actions;
- instrument model, range, resolution, calibration status, and synchronization;
- environmental or mechanical configuration, including every added mass;
- fitted value, units, uncertainty/confidence interval, residuals, and method;
- excluded samples and the reason for every exclusion; and
- pass/fail result against a criterion established before the run.

Raw data is immutable. Derived reports name their source bundle and analysis
version. A value moves from `estimated` to `characterized` only after a
repeatable test and a withheld validation run support it. The corresponding
file under `config/plant/` or `config/calibration/` must contain provenance and
uncertainty; controller source must not contain copied calibration constants.

Recommended result layout:

```text
results/<date>-<test-id>-<run-id>/
  manifest.json
  records.jsonl
  external_measurements.csv
  analysis.json
  report.md
  plots/
```

The `results/` tree is generated and ignored by Git. Reviewed, compact
characterized parameters belong in versioned configuration; large raw data
requires a separately identified archive rather than Git history.

## 2. Confirmed mechanism topology

| ID | Fact | Status | Basis | Consequence |
| --- | --- | --- | --- | --- |
| TOP-001 | Arm permits unlimited complete rotations and reversals | confirmed | Direct inspection of the installed mechanism | No absolute arm-position hard stop or travel abort |
| TOP-002 | Pendulum permits unlimited complete rotations and reversals | confirmed | Direct inspection of the installed mechanism | Pendulum state must support multiple revolutions |
| TOP-003 | Pendulum analog signal crosses the rotating joint through a slip ring | confirmed | Direct inspection of the installed mechanism | Cable winding is not an arm/pendulum travel limit; slip-ring noise/contact behavior still requires measurement |
| TOP-004 | Pendulum sensor is listed as WDD35D4-5K conductive-plastic potentiometer | supported, exact markings to verify | Existing mechanism README | Continuous mechanical rotation does not prove a valid 360-degree electrical output |

Arm and pendulum positions remain continuous, unwrapped estimator coordinates.
Controllers may wrap a copy of pendulum angle to compute downward or upright
error. Safety bounds apply to rate, acceleration, duty, current, temperature,
sensor validity, and swept-volume clearance—not absolute accumulated angle.
Arm excursion remains a useful performance metric, not a physical travel
limit.

## 3. Existing mechanical measurements

| ID | Quantity | Current value | Status and origin | Next action |
| --- | --- | ---: | --- | --- |
| MEC-001 | Arm pivot-to-pendulum plane | 0.156 m drawing; approximately 0.155 m direct check | drawing-supported and directly confirmed | Repeat with endpoints and uncertainty recorded |
| MEC-002 | Arm and pendulum plate width | 0.036 m | directly measured | Preserve measurement method and uncertainty |
| MEC-003 | Plate thickness | 0.003 m | directly measured | Preserve measurement method and uncertainty |
| MEC-004 | Pendulum assembly mass | 0.154 kg | directly weighed | Record scale resolution and repeat measurements |
| MEC-005 | Pendulum COM from pivot | 0.065 m +/- 0.0005 m | directly balanced | Repeat with documented support geometry |
| MEC-006 | Pendulum pivot inertia | 0.00106 kg m² | derived from mass, COM, and approximately 0.652 s video period | Repeat with base rigidly fixed and validate on withheld decay |
| MEC-007 | Pendulum viscous damping | 0.00017 N m s/rad | preliminary video-envelope fit | Repeat with rigid base; test Coulomb/friction residuals |
| MEC-008 | Effective driven-arm inertia | 0.001073 kg m² | lower-bound 156 x 36 x 3 mm steel-plate calculation | Identify complete arm, hub, sensor, gearbox, and reflected motor inertia |
| MEC-009 | Arm friction | 0.002 N m s/rad | engineering placeholder | Identify bidirectionally from coast/drive trajectories |
| MEC-010 | Base plate to arm-axis vertical support | 0.170 m | directly measured | Repeat with endpoints and uncertainty recorded |
| MEC-011 | Pendulum pivot-to-end radius | 0.135 m | drawing-supported and directly measured | Repeat with endpoints and uncertainty recorded |

The separate assembly mass measurement that includes base, motor, hardware,
arm, and angle-sensor hardware is 0.576 kg. It is contextual and must not be
inserted into a rotating inertia calculation without separating stationary and
rotating components.

## 4. Pendulum angle sensor characterization

The WDD35D4-5K is commonly sold as a 5 kOhm, three-terminal, continuously
rotating conductive-plastic potentiometer. Marketplace descriptions of “360
degree rotation” describe mechanical motion and do not establish a 360-degree
valid electrical angle. No trustworthy exact-part datasheet established the
installed unit's effective electrical angle or dead-zone width, so these were
measured on Blue AI0. After mechanical indexing, the down/9/upright/3-o'clock
readings were 3933/2855/1806/746 counts. The fitted valid span is 347.361
degrees; the 12.639-degree floating-wiper gap is centered 20.613 degrees before
downward.

All tests in this section run with motor power physically disconnected.

| ID | Measurement | Procedure | Required output / acceptance |
| --- | --- | --- | --- |
| PEN-001 | Wiring and safe voltage range | Verify low, excitation, and wiper by resistance; rotate slowly while measuring wiper before connecting AIN0 | Wiper remains within 0–1.8 V ADC rails; pinout recorded |
| PEN-002 | ADC count versus physical angle | Record raw ADC and an independent angular reference through at least three slow forward and reverse revolutions | Periodic calibration curve, direction, offset, repeatability, and residual plot |
| PEN-003 | Electrical dead zone | Sample densely through every discontinuity in both directions and at several speeds | Start/end angle, width, output behavior, hysteresis, and invalid-count rule |
| PEN-004 | Slip-ring/contact artifacts | Hold at many angles, gently move the mechanism, then repeat continuous rotations | Dropout/spike rate, affected angles, duration distribution, and validity threshold |
| PEN-005 | Stationary noise and drift | Log downward, upright, and points adjacent to the dead zone for at least 60 s each | Mean, RMS/peak noise, drift, rail margin, and spectra |
| PEN-006 | Dynamic lag | Compare ADC response with an independent angle reference during manual oscillation over expected rates | Latency, bandwidth, phase lag, and any speed-dependent invalidity |
| PEN-007 | Wrap/unwrap estimator | Replay repeated forward/reverse rotations and dead-zone crossings | No false revolution changes; continuous angle and velocity recover after each valid crossing |
| PEN-008 | Motor interference | Repeat stationary and slow-rotation noise tests during separately approved low-energy motor commands | Quantified conducted/mechanical interference and filter requirement |

The simulator now uses the measured cyclic span, gap position, negative raw
count slope, and arbitrary full-range gap values. Count noise, periodic
dropout, bounded rate propagation, and wrap recovery remain configurable for
sensitivity testing. Dynamic noise, hysteresis, latency, and motor interference
still require the physical tests above.

The calibration profile must store the raw-to-wrapped-angle mapping, polarity,
valid sectors, dead-zone hysteresis, noise model, maximum trustworthy angular
rate, and reset behavior. During an invalid sector the estimator may propagate
angle only for a separately bounded interval using prior angle/rate; it must
mark the measurement invalid and must not invent an ADC interpolation across
the resistive-track gap.

To calibrate an adjustable dead-zone placement with motor power disconnected:

1. Excite the potentiometer from the Blue's 1.8 V ADC rail and monitor raw AI0.
2. Rotate slowly through the floating sector in both directions and mark the
   last repeatable low-count angle and first repeatable high-count angle; do not
   mistake random intermediate counts for a valid wrap.
3. Loosen the sensor index adjustment and rotate the sensor body/shaft relation
   so the gap lies before downward in the tested rotation direction.
4. Use a stable downward target near 3950 counts; 3925--3975 is acceptable for
   this installed span and places downward beyond the high-count gap edge.
5. Tighten the adjustment, then remeasure down, both horizontals, upright, and
   both gap edges. Accept only if downward is stable, upright is far from the
   gap, and the gap center is roughly 15--25 degrees before downward.
6. Record connector viewpoint and rotation direction with the readings so the
   controller polarity is not inferred from ambiguous clockwise terminology.

The target count is mechanism-specific: replacement sensors must repeat this
procedure rather than copying 3950 without measuring their span and gap.

## 5. Arm encoder characterization

All initial encoder tests run with motor power physically disconnected. The
incremental encoder can represent unlimited mechanism rotation, while its
hardware/software counter has finite width and eventually wraps.

| ID | Measurement | Procedure | Required output / acceptance |
| --- | --- | --- | --- |
| ENC-001 | Supply and output topology | Verify operation and A/B voltage at 3.3 V before connecting eQEP | Logic levels safe for Blue; pull-up/buffer decision recorded |
| ENC-002 | Direction and scale | Turn the arm through at least ten forward and reverse revolutions | Calibrated sign and counts/revolution with repeatability |
| ENC-003 | Quadrature integrity | Observe A/B phase and count while reversing and moving at varied manual speeds | No unexplained illegal transitions or direction errors |
| ENC-004 | Counter rollover | Inject/replay values across hardware counter boundaries and, if safe, verify the installed API semantics | Wrap-safe extended count without position discontinuity |
| ENC-005 | Reset/startup | Restart acquisition at several physical angles | Explicit zero/reference behavior; no implied absolute angle |
| ENC-006 | Maximum rate | Increase bounded motor speed only after powered-test approval | Rate margin, missed-count bound, and encoder-rate fault threshold |

## 6. Motor, driver, and supply characterization

Powered tests require the native bounded service, physical cutoff, independent
watchdog disconnect, fuse/current-limited 2S source, external current
measurement, cleared swept volume, and the gates in `BRINGUP.md`. Never use a
prolonged stall test.

### Open-connector M1 validation ledger

The 2026-12-21 motor-disconnected validation used the native
`m1-initial-scope-v1` recipe, a battery-powered HANMATEK HO52 connected across
M1, and a measured 7.54--7.64 V battery rail. Repeated runs visibly produced
the expected PWM pulse stream. Native telemetry reported exactly 0.100 s of
DRIVE at 0.05 requested duty, normal recipe completion, zero faults, automatic
return to DISARMED/STANDBY, and refusal to repeat from another START without a
new CONFIGURE. A separate 0 V run proved START remained rejected with generation
zero and no DRIVE time. These results validate the open-connector software and
M1 signal path only; they do not validate motor current, polarity, motion, or
connected-load safety.

The first connected-test candidate is deliberately lower authority: 0.02 duty
for 50 ms with a 1 rad/s arm-speed abort and 10 s cooldown. At the recipe's
maximum admitted 8.5 V, the updated quasi-static model (`Rm = 3.95 ohm`,
`Rdriver = 0.30 ohm`, `Ke = Kt = 0.0107`) predicts 0.040 A initial current,
0.144 rad/s peak true arm speed, and 0.0342 rad peak arm displacement. These are
model projections, not hardware bounds: PWM/inductance, stiction, drivetrain
inertia/loss, source dynamics, and installed mechanical configuration remain
uncertain. The preview explicitly reports `hardware_authorized=false`.

| ID | Measurement | Procedure | Required output / acceptance |
| --- | --- | --- | --- |
| MOT-001 | Winding resistance | Use a low-energy four-wire or validated voltage/current method in both polarities and at recorded temperature | Resistance and temperature coefficient/uncertainty |
| MOT-002 | Winding inductance | Measure with an LCR meter at documented frequency or fit bounded current-step data | Inductance range and electrical time constant |
| MOT-003 | Motor/encoder polarity | Apply very short low-duty pulses in each direction | Complete: raw +15% produced -35 counts (~-11.7 degrees); raw -15% then produced +18 counts (~+6.0 degrees). `s_m = -1`; attached-pendulum loading prevents interpreting magnitude asymmetry as a motor property |
| MOT-004 | No-load speed/current | Sweep conservative duty/bus voltage in both directions with cooldowns | Speed/current/voltage curves and asymmetry |
| MOT-005 | Back-EMF and torque constants | Fit complete voltage, current, and speed trajectories; cross-check SI consistency | Ke, Kt, covariance, and validation residuals |
| MOT-006 | Driver loss and supply sag | Compare bus, motor-terminal voltage, and current across approved duties | Bridge drop/resistance and source resistance |
| MOT-007 | Coast versus brake | Start from bounded speeds and command each bridge mode | Deceleration, current, stopping angle/time, and regeneration behavior |
| MOT-008 | Acceleration/reversal envelope | Progressively test only after matching low-authority simulation and review | Peak/RMS current, speed, acceleration, temperature, and model residuals |
| MOT-009 | Thermal response | Repeat an approved representative duty cycle with winding/driver temperature observations | Conservative duration/cooldown envelope; no extrapolation from peak rating alone |

The first mapped-polarity response sweep used separate 250 ms one-shot recipes
with the pendulum attached and returned to STANDBY after every point. It is a
coupled mechanism-response check, not a motor-only identification sweep.
Counts include coast-down through the final status sample; peak speed and
minimum battery are taken only from the 50 powered samples. Motor current was
not electronically logged and remains an open external-instrument measurement.

| Controller duty | Final count change | Final angle | Peak speed | Minimum battery |
| ---: | ---: | ---: | ---: | ---: |
| +20% | +70 | +23.3 degrees | 1.624 rad/s | 8.091 V |
| -20% | -61 | -20.3 degrees | 1.205 rad/s | 7.941 V |
| +25% | +112 | +37.3 degrees | 1.862 rad/s | 8.013 V |
| -25% | -129 | -43.0 degrees | 1.848 rad/s | 7.984 V |

The sign mapping is correct. The unequal displacement and speed combine motor,
arm, pendulum angle/velocity, and pendulum-to-arm reaction torque; the four
pulses did not begin from a controlled common pendulum state. They therefore
cannot establish directional motor friction or driver asymmetry. Motor-only
fitting requires the pendulum detached or mechanically constrained, measured
current, repeated trials, and controlled initial conditions. Attached-pendulum
trials instead belong under coupled mechanical model validation.

The sweep was then repeated with the pendulum physically removed, the arm and
encoder retained, and the battery disconnected while each next one-shot daemon
was prepared. Each pulse began only after battery reconnection, an in-range
voltage check, and a separate operator START confirmation.

| Controller duty | Final count change | Final angle | Peak speed | Minimum battery |
| ---: | ---: | ---: | ---: | ---: |
| +20% | +151 | +50.3 degrees | 2.755 rad/s | 8.009 V |
| -20% | -151 | -50.3 degrees | 2.550 rad/s | 7.844 V |
| +25% | +255 | +85.0 degrees | 3.877 rad/s | 7.907 V |
| -25% | -260 | -86.7 degrees | 3.381 rad/s | 7.825 V |

Detached-pendulum displacement is nearly symmetric: exactly equal at 20% and
within 2.0% at 25%. Peak speed is 8.0% higher in the positive direction at 20%
and 14.7% higher at 25%. Battery minima are also lower in the negative trials,
but sequential sampling, ADC variation, and battery state are confounded.
Repeated interleaved trials with measured current are required before assigning
the speed difference to motor, gearbox, driver, or supply.

The maintained `detached-arm-system-id-v1` experiment supplies that repetition
without requiring motor-current telemetry. Its 13 magnitude/duration pairs span
12.5--75% duty and 25--500 ms, use both signs, and repeat in five balanced
blocks for 130 pulses. The first block qualifies peak duty progressively;
subsequent pair order and sign-first order are deterministic randomizations from
seed 4087. A pulse is followed by at least 5 s in STANDBY and must then remain
within 2 encoder counts and 0.05 rad/s for 1 s. Failure to settle within 20 s
aborts the run. The last pulse of each block waits at least 10 s.

Because current is unavailable, identification from this dataset is limited to
lumped duty-to-motion parameters: deadband, directional gain, effective
inertia/torque ratio, Coulomb friction, and viscous/electrical damping. It
cannot independently separate winding current, torque constant, gearbox
efficiency, driver loss, and mechanical inertia.

The first contiguous attempt completed five pulses and stopped during pulse 6
on the original single-sample battery interlock. A lone 8.773 V sample followed
normal 8.00--8.09 V readings during a -20%, 100 ms command. Native STANDBY and
the outer runner both stopped correctly. The maintained backend now requires
two consecutive out-of-range samples after an in-range observation, rejecting
sustained voltage within 10 ms while tolerating one switching/ADC transient.

The fresh retry completed all 130 pulses with zero faulted or aborted records.
Native logs contained one summary each; observed battery samples spanned
7.385--8.569 V and peak filtered arm speed was 5.773 rad/s. Blocks 1--4 trained
the initial fit and randomized block 5 was held out. The original parameter
reduction produced 460.27 counts holdout trajectory RMSE. A lumped model with
direction-specific drive gain and Coulomb losses produced 20.27 counts holdout
RMSE; the all-data refit produced 18.11 counts RMSE.

The final acceleration parameters are versioned in
`config/detached_arm_model/identified_v1.yaml`. Positive and negative drive
gains are 14.115 and 15.043 rad/s^2 per volt-duty, versus 46.933 from the prior
ideal reduction. At a representative 7.85 V, fitted breakaway duty is about
3.8% positive and 5.8% negative, explaining the previous model's low-duty
error. These ratios validate a detached-arm predictor but do not uniquely
determine physical torque or effective inertia for the coupled equations.

## 7. Coupled mechanical characterization

The maintained `attached-pendulum-system-id-v1` profile repeats the exact
detached 130-pulse plan and seed. Before every START, it additionally requires
the pendulum ADC to remain within 3925--3975 counts for a full second. The
stationary channel measured 11 counts peak-to-peak over 200 samples, so the
settling criterion permits 20 counts while retaining the arm's 2-count and
0.05 rad/s limits.

The 2026-12-22 attached run completed pulses 1--129 with zero dropped records.
Pulse 130 completed mechanically, but its logger reported 597 dropped records;
that file remains evidence but is excluded from analysis. A targeted repeat of
the same deterministic pulse (-25% for 500 ms) completed with zero faults,
aborts, or dropped records. Reproducible analysis combines primary pulses
1--129 with that explicit pulse-130 recovery rather than silently replacing
the original file.

Relative to paired detached trials, median peak arm travel fell to 47.1%. The
local attached-pendulum arm fit produced effective positive/negative gains of
6.415 and 5.896 rad/s^2 per volt-duty, versus 14.115 and 15.043 detached. Its
block-5 holdout RMSE was 33.46 encoder counts and all-data RMSE was 28.43
counts. These values describe local arm response with the pendulum near down;
they do not identify the full angle-dependent coupled Furuta dynamics.

Pendulum telemetry also confirmed the calibration's known limitation. Nineteen
traces contained impossible adjacent ADC jumps while crossing the potentiometer
dead zone and are excluded from pendulum-angle extrema, though their arm logs
remain valid. The other 111 traces had a median peak pendulum deflection of
12.13 degrees and a maximum of 25.53 degrees. Controller/estimator work must
therefore treat the dead zone as missing data using continuity and timeout
rules; raw 0--4095 wrap arithmetic alone is insufficient.

The versioned local fit is in
`config/attached_pendulum_arm_model/identified_v1.yaml`. The analysis command is
implemented by `python -m pidpendulum.coupled_system_id_analysis`; its report
records the split primary/recovery provenance and per-pulse validity flags.

| ID | Measurement | Procedure | Required output / acceptance |
| --- | --- | --- | --- |
| CPL-001 | Pendulum free decay | With motor disabled and base rigidly mounted, record multiple amplitudes and repeated rotations if applicable | Period versus amplitude, damping model, and sensor-validity overlay |
| CPL-002 | Driven-arm effective inertia/friction | Fit bidirectional low-energy acceleration and coast trajectories | Effective inertia, viscous/Coulomb friction, asymmetry, residuals |
| CPL-003 | Small-signal coupled response | Run bounded stepped-sine/chirp only after sensor and motor gates | Arm/pendulum gain/phase, current, nonlinear distortion, and uncertainty |
| CPL-004 | Swing-up model validation | Compare progressively bounded no-capture motions with simulation | Energy-flow sign, phase, current, and trajectory residuals before capture is enabled |
| CPL-005 | Added-mass configurations | Measure mass, COM, placement, and repeat validation for each configuration | Separate immutable plant profile and acceptance report per configuration |

### 7.1 Automated arm-excited free decay

The first automation slice is implemented by the allocation-free native
`ArmPositionExcitationController` and the versioned
`config/arm_excitation/free_decay_v1.yaml` profile. It captures the initial arm
angle, follows a quintic minimum-jerk trajectory 15 degrees out and back over
1.5 seconds, then holds the captured angle while pendulum decay is recorded.
The same C++ class is exposed to Mac simulation through the host-only Python
binding; no duplicate Python control equation is maintained.

The controller consumes measured arm position and velocity and locally limits
duty magnitude and slew. Invalid 200 Hz timing, excessive arm velocity, or
excessive tracking error latches STANDBY. The experiment layer must additionally
require the returned arm to remain within 1 degree and 0.05 rad/s for one
second before marking the 30-second decay interval usable. All measured arm
motion, duty, battery voltage, raw pendulum ADC, and ADC-validity decisions must
remain in the evidence bundle so fitting can use arm motion as a known input.

This profile is currently `simulation_only` and explicitly denies Blue motor
authorization. Its initial nominal nonlinear simulation reached 0.283 rad,
returned to -0.0007 rad, held without abort, and requested at most 4.81% duty;
the pendulum remained within approximately +/-3.1 degrees. The remaining
promotion sequence is model-uncertainty simulation, daemon/logging dry-run
integration, then progressively bounded Blue tuning that demonstrates return
and hold accuracy before automated repetitions are permitted.

The deterministic uncertainty sweep subsequently passed all 36 balanced cases.
It varied motor constants by +/-20%, arm inertia by -25/+25%, arm friction by
-50%, pendulum pivot inertia by +/-15%, pendulum damping by -50/+100%, battery
voltage from 6.5 to 8.5 V, initial pendulum angle by +/-10 degrees, ADC noise,
both trajectory directions, and two combined interaction corners. Worst hold
error was 0.333 degrees and worst duty was 6.47%; no controller aborted. All
decay-window pendulum samples remained outside the modeled dead zone. Peak
pendulum deflection ranged from 2.70 to 3.29 degrees, sufficient for a small-
amplitude decay estimate but not for identifying amplitude-dependent damping.

The motor-disabled daemon integration now also passes on both Mac and Blue. It
runs the same C++ controller through 200 Hz scheduling, supervisor IPC, lease
renewal, safety filtering, and output limiting without selecting librobotcontrol
or any physical motor backend. Native JSONL evidence includes raw/estimated
arm and pendulum state, requested/applied duty, controller phase, smooth target
position/velocity, completion/abort state, and an explicit dropped-record count.
The Blue test traversed outbound, return, and hold with zero faults and zero
dropped records. The profile is therefore `dry_run_validated`, while
`blue_motor_authorized` remains false pending progressively bounded powered
position-loop tuning and measured return/hold acceptance.

## 8. Timing and runtime characterization

| ID | Measurement | Procedure | Required output / acceptance |
| --- | --- | --- | --- |
| TIM-001 | ADC acquisition latency/jitter | Timestamp acquisition under idle and loaded conditions | Distribution and conservative bound |
| TIM-002 | 200 Hz loop timing | Run native daemon under representative CPU, I/O, logging, and network load | Release/execution/lateness/WCET distributions and missed deadlines |
| TIM-003 | Actuation delay | Correlate applied command timestamp with measured motor-terminal response | Delay and jitter model used by simulation |
| TIM-004 | Supervisor lease | Delay/kill Python and interrupt IPC at controlled times | Native safe response within declared bound |
| TIM-005 | Hardware watchdog | Stop heartbeat and separately stop the native process/OS | Independent motor-power removal time and reset requirements |

## 9. Safety and fault-response characterization

Unlimited rotation removes an absolute angle hazard but not rotational kinetic
energy, collision with the swept volume, overspeed, sensor invalidity, current,
or thermal hazards.

| ID | Fault or limit | Required validation |
| --- | --- | --- |
| SAF-001 | Pendulum ADC dead zone/dropout/rail | Validity flag and bounded estimator propagation; controller enters declared safe mode when timeout expires |
| SAF-002 | Encoder dropout/jump/rollover | Wrap is accepted; impossible jumps/rates fault without corrupting continuous position |
| SAF-003 | Overspeed | Predictive duty reduction or safe bridge action occurs before the measured speed boundary |
| SAF-004 | Overcurrent/current-model disagreement | External limit protects hardware; telemetry retains unclipped measured/modeled values |
| SAF-005 | Undervoltage/supply disconnect | Output becomes safe and re-arm is explicit |
| SAF-006 | Deadline miss/stale sample | Native daemon applies the configured safe bridge mode within its numeric bound |
| SAF-007 | Process, signal, exception, and lease loss | Motor output and independent watchdog response are measured, logged, and latched as designed |
| SAF-008 | Swept-volume intrusion | Physical exclusion and cutoff procedures prevent contact despite unlimited rotation |

## 10. Required artifacts and promotion gate

Before upright stabilization or powered swing-up, the repository must contain:

1. a versioned calibration profile covering `PEN-*` and `ENC-*` results;
2. a characterized plant profile covering accepted `MOT-*` and `CPL-*` fits;
3. raw-data archive identifiers and reproducible analysis commands;
4. withheld validation reports with declared residual metrics;
5. numeric timing and fault-response limits from `TIM-*` and `SAF-*` tests;
6. matching simulation scenarios for every powered recipe; and
7. an approval record for the exact mass, supply, fuse, wiring, controller,
   duty, speed, current, duration, temperature, and cooldown envelope.

Simulation success cannot promote a hardware parameter. Hardware measurements
cannot silently change controller authority. Both require reviewed, versioned
configuration changes and complete regression checks.
