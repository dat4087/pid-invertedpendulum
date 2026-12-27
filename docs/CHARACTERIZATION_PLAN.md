# Characterization and calibration plan

Status: authoritative measurement ledger and test checklist. Values marked
`estimated` or `pending` must not be promoted to hardware limits or
characterized profiles. Detailed implementation rationale remains in the
[architecture](SIMULATOR_AND_CONTROLLER_ARCHITECTURE.md), while physical setup
and execution gates remain in the [bring-up guide](BRINGUP.md).
The cross-cutting evidence, identification, residual-model, predictive-control,
and learning strategy is maintained in the
[model identification and learning plan](MODEL_IDENTIFICATION_AND_LEARNING_PLAN.md).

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
| PEN-009 | Dynamic gap traversal | Manually cross both gap edges in both directions at several measured angular rates while logging raw ADC and estimator validity at 200 Hz | Gap residence-time distribution, recovery error/latency, and process/measurement uncertainty bounds for model-based prediction |

The simulator now uses the measured cyclic span, gap position, negative raw
count slope, and arbitrary full-range gap values. Count noise, periodic
dropout, bounded rate propagation, and wrap recovery remain configurable for
sensitivity testing. Dynamic noise, hysteresis, latency, and motor interference
still require the physical tests above.

An earlier constant-velocity simulation comparison faulted at the modeled gap
after exhausting its provisional 50 ms propagation interval. The simulation-
first nonlinear estimator now predicts from applied motor action and corrects
from the arm encoder through the gap; both 35% and 40% diagnostic cases retain
pendulum validity. This does not validate its covariance assumptions. Before a
powered swing-up test, manual gap traversals must measure recovery error versus
speed and set the model estimator's uncertainty limits.

The first motor-disconnected `PEN-009` capture recorded 6,000 contiguous raw
samples over 30 seconds at a requested 200 Hz while the pendulum was manually
rotated in both directions at varied speeds. The acquisition executable never
constructs the motor API and reported 0 V battery input. ADC values covered the
complete 0--4095 range. The trace contains endpoint rail holds plus arbitrary
intermediate values during crossings: 35 adjacent changes exceeded 1,000
counts, grouped into 23 discontinuity bursts. Directly observed burst spans had
a 5.00 ms median and 225 ms maximum. These spans are lower bounds on corruption,
not complete gap residence times, because both 0 and 4095 are also legitimate
track endpoints. An independent angle reference or controlled known-speed
traversal is still required to label every gap sample.

Sampling interval median was 4.998 ms, with 8.232 ms p99 and 12.111 ms maximum;
release lateness was 0.409 ms median, 3.710 ms p99, and 7.506 ms maximum. These
timing results describe the non-real-time diagnostic process and must not be
substituted for `TIM-002`. Reproduce the offline report with:

```sh
pixi run pen009-analysis \
  --input <capture.jsonl> \
  --output <new-report-directory>
```

The estimator must therefore reject ADC corrections by innovation consistency;
successful device readout alone cannot assert pendulum measurement validity.

The sensor-only estimator runtime provides the follow-on PEN-009 qualification.
Its JSON-lines output preserves each raw E1/AI0 sample beside native state,
covariance, and innovation diagnostics. Run it while manually traversing and
reversing inside the gap, then use `pixi run estimator-capture-replay <log>` on
the Mac. This checks that the deployable ARM estimator and Python reference
make the same validity and innovation decisions before any motor-driven test.

The first full-range manual estimator capture covered ADC codes 0--4095 with 59
adjacent jumps over 1,000 counts. Ongoing hand torque was an unmodeled
disturbance and the native estimator rejected 4,267 of 6,000 pendulum
corrections. An apparent 11-decision ARM/Python disagreement was traced to the
capture executable supplying a fixed 5 ms interval while Python used measured
timestamp deltas. With matched nominal timing, all decisions agreed and maximum
differences fell to 3.1 microrad and 0.000021 rad/s; the executable now supplies
measured deltas. The trace remains useful as an adversarial gate case, not as
evidence of estimator accuracy. Repeat qualification with free motion after
release and an independent angle reference, and define bounded invalidation and
reacquisition after a long rejection sequence.

The first bounded policy invalidates pendulum state after 20 consecutive
rejections and reacquires only after six mutually consistent non-rail samples.
The initial 64-count rail exclusion reacquired at ADC 4030 and 68 during the
first forced test, too close to the observed gap. The revised exclusion is 256
codes at each endpoint; the maximum adjacent
decoded step is 0.15 rad. PEN-009 free-motion analysis must measure false
reacquisition, recovery delay, and recovery angle/rate error before these values
can be treated as characterized.

The first correctly synchronized free release began near the measured
9-o'clock ADC code (about 2855), covered the full 0--4095 range, and produced 60
innovation-rejection bursts. The longest burst was 19 samples/95 ms, so
pendulum validity remained asserted and the six-sample reacquisition path was
not entered. ARM/Python replay made identical decisions with sub-microradian
position difference. Accepted post-correction residual was 0.00032 rad median,
0.0036 rad p99, and 0.0077 rad maximum. These residuals measure internal
measurement agreement, not error from physical truth; an independent angle
reference remains required for final covariance and recovery qualification.

The 256-count guard confirmation produced the intended hardware lifecycle:
validity cleared after sustained rejection, stayed invalid for 300 ms, and
reacquired at ADC 3819 (276 counts below full scale). Three later 30 ms
covariance-qualified invalid intervals recovered while moving to the hold
position. Native/Python decisions matched across all 3,000 samples. This
qualifies the provisional invalidation/reacquisition mechanism, while absolute
angle/rate recovery error still awaits an independent reference.

Simulation regressions now include reversals from both gap edges at multiple
depths and speeds, including unmodeled velocity reversal. They preserve the
estimator's initialized revolution branch and recover bounded angle/velocity or
invalidate. Physical validation still requires an independent angle reference;
raw potentiometer data cannot reveal an absolute revolution offset.

Replaying the current deployable estimator over both original PEN-009 raw
captures provides a stronger offline check before collecting more data. The
first 6,000-sample trace remained valid, with 100 rejected corrections and a
maximum rejection run of 10. The second trace produced 1,047 rejected
corrections, 275 invalid samples, and 32 completed reacquisitions. None changed
the internally selected branch by pi radians or more, but five recovery
position changes exceeded 1 radian and two recovered rates exceeded the
controller's 15 rad/s envelope, peaking at 21.73 rad/s. The latest estimator
therefore passes internal branch-continuity checks on this evidence but does
not yet pass every physical-plausibility check. Because the trace lacks an
independent angle reference, these events cannot be labeled as correct motion
or false recovery; conservative rate qualification should be added before
hardware swing-up commissioning.

The resulting qualification retains the six-sample continuity rule and adds a
0.5 rad maximum disagreement between the first candidate and propagated state,
plus a 15 rad/s maximum recovered rate. The bounds retain every recovery in the
seven prior coupled-excitation logs: the affected -2.5, +3, -4, and incomplete
+5 degree traces still recover in 6--12 samples. On PEN-009 capture 002,
completed recoveries fall from 32 to 16, no accepted recovered rate exceeds
15 rad/s, and no internal branch change reaches pi radians. Ambiguous evidence
now leaves the estimator invalid for longer rather than forcing a weakly
supported state reset. The remaining absolute-revolution limitation still
requires independent truth if it must be resolved experimentally.

PEN-007 closes that qualitative-truth gap with two motor-free guided captures.
Each begins and ends at down with 3 s stationary holds and contains five
continuously counted revolutions without reversal. Down toward 9 o'clock is
positive estimator motion; down toward 3 o'clock is negative. The estimator
capture records raw ADC, unwrapped state, innovation/gate, rejection run,
prediction validity, reacquisition progress, and completed recovery count at
200 Hz. `pixi run monotonic-rotation-analysis` requires the cyclic front-end
change to agree with signed `5 * 2*pi` within 0.5 rad, exactly five confirmed
wraps, no step of pi or more, and no opposite step beyond 0.06 rad. It retains
EKF monotonicity and rate metrics as diagnostics. Video or observed turn count
supplies the monotonic physical premise; the potentiometer cannot supply that
premise about itself.

The positive five-turn capture `monotonic-rotation-positive-003` disproved the
assumption that rail exclusion plus nearest-model-branch selection was enough.
Its raw trace contains five smooth descending track ramps, but every gap also
contains low-rail samples followed by arbitrary intermediate codes before
stable high-rail reentry. The former estimator finished only 0.085 rad from
its starting branch instead of advancing approximately `10*pi` rad.

The ADC front end now owns cyclic topology. A direction-qualified endpoint
approach enters an explicit gap state; arbitrary codes are withheld from the
estimator; six consecutive samples at the opposite endpoint confirm a wrap;
and stable return to the source endpoint confirms an in-gap reversal without
changing the turn count. Endpoint hysteresis prevents stationary rail noise
from immediately creating the opposite wrap. Replaying capture 003 recognizes
exactly five wraps and reconstructs 31.508 rad versus 31.416 rad expected,
with no opposite cyclic step above 0.06 rad and no step of pi or more. This
front-end result, rather than EKF behavior under hand-applied torque absent
from the plant model, is the PEN-007 topology acceptance criterion.

The first negative capture, `monotonic-rotation-negative-001`, supplied that
reverse-direction evidence. It began at ADC 3938, traversed five high-to-low
gaps, and returned near down. The initial decoder missed the first crossing
because startup occurred inside the high-end hysteresis band; later crossings
were consequently assigned the wrong topology. Startup hysteresis now unlocks
an endpoint after at least 64 counts of directed motion deeper toward its rail,
which is well beyond the observed stationary noise. Replay then recognizes
exactly five negative wraps and reconstructs -31.170 rad versus -31.416 rad
expected, with no opposite cyclic step beyond 0.06 rad and no pi-sized cyclic
jump. A 0.1 s endpoint window is used for this capture because acquisition and
operator motion began together; future cues must start acquisition first and
preserve the documented 3 s stationary hold.

The attended `cyclic-reversal-001` capture then exercised a completed
high-to-low crossing, its immediate low-to-high return, and five shallower gap
entries with reversals. It exposed an overly conservative post-crossing rearm:
the first crossing counted but the return did not because the excursion toward
5 o'clock remained below the former 512-count central-track threshold. A
confirmed destination now uses a 128-count away-from-rail rearm threshold,
still well beyond endpoint noise. Replay identifies exactly two completed
crossings at 12.935 s and 14.915 s, net turn count zero, zero additional wraps
from the shallow reversals, zero pi-sized cyclic steps, and identical starting
and ending continuous angle.

High-speed replay qualification follows from the finalized hybrid trajectory.
The nominal simulation peaks at 26.27 rad/s globally and 24.75 rad/s while the
simulated wiper is in its electrical gap. At 200 Hz, six consecutive endpoint
samples cannot be assumed at those rates. The cyclic front end therefore uses
a rate-sensitive approach band: 32 counts for slow motion and 128 counts when
the observed step is at least 32 counts. A completed crossing requires three
destination samples, while the more ambiguous return-to-source decision still
requires six samples. Synthetic floating-gap traversals at +/-26.5 rad/s pass
in both the Python reference and allocation-free native implementation. Both
physical five-turn captures also retain their exact signed wrap counts and
cyclic continuity. The present evidence qualifies the nominal modeled gap
speed, but does not establish reliable decoding at 30 rad/s or above; that is
an explicit commissioning limit rather than an extrapolated capability.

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

### 6.1 Steady-speed, coast, and brake follow-up

The next detached-arm experiment reuses the characterized M1/encoder boundary
but replaces short pulses with a native-owned compound action. Six duty levels
from 15% through 65%, two command signs, COAST and BRAKE terminal modes, and
three randomized blocks produce 72 trials. Each trial contains five seconds of
DRIVE followed by ten seconds in its selected terminal mode. Battery voltage,
encoder position/rate, requested action, and applied action remain in the same
200 Hz native log.

This experiment estimates steady speed versus applied bus-voltage duty,
directional powered loss, long coast decay, and effective electrical braking.
Comparing COAST and BRAKE after matched nominal plateaus isolates bridge/motor
braking from mechanical drag. It does not independently identify current,
motor torque constant, gearbox efficiency, or driven inertia. Those remain a
lumped relationship until current or known-added-inertia evidence is added.

The committed profile is
`config/motor_system_id/detached_arm_steady_decay.yaml`. Native admission
allowlists every sign, duty, duration, terminal mode, and the 70 rad/s abort
ceiling. The two-phase controller owns both intervals; lease loss, invalid
state, overspeed, or malformed timing substitutes STANDBY and permanently
aborts the one-shot.

The 2026-12-24 physical run completed all 72 trials with no aborts, faults, or
dropped records. Every log contains exactly 1,000 DRIVE samples and 2,000
native-owned terminal samples. Final-second encoder regression measured
approximately +18.3 rad/s and -20.6 rad/s at the 65% endpoints. One positive
15% trial (index 67) did not break away; the other 71 reached a moving plateau.
This isolated failure at the lowest command is direct evidence of the
previously observed position-dependent stiction, not a reason to fit a zero
speed into the continuous moving regime.

For moving trials, steady speed versus bus-voltage duty is highly linear. The
positive fit is 3.9073 rad/s per V-duty with a -1.5463 rad/s intercept
(`R2=0.99744`); the negative fit is 4.3843 with a +1.7550 rad/s intercept
(`R2=0.99595`). The existing short-pulse model implies slopes of 3.8377 and
4.0899 respectively, so the independent long-plateau evidence differs by only
1.8% positive and 7.2% negative. This strongly supports the identified drive
conversion in the moving regime while preserving a distinct low-duty
breakaway model.

The fitted terminal equation is
`abs(omega_dot) = decay*abs(omega) + coulomb`. COAST produced positive/negative
`(decay, coulomb)` pairs of `(0.3813 1/s, 8.5138 rad/s2)` and
`(0.6770 1/s, 5.3181 rad/s2)`. BRAKE produced `(4.7564, 6.8435)` and
`(4.2100, 5.5397)`. At 20 rad/s these fits predict 15.00/14.85 rad of COAST
travel but only 3.39/3.88 rad of BRAKE travel, a 74--77% reduction. The
terminal trajectory RMSE is 0.07--0.20 rad. These direction-specific results
supersede the earlier weakly constrained shared COAST decay estimate for
detached-arm terminal behavior. They are promoted through the explicit v2
effective-drive path below rather than changing historical coupled profiles.

Randomized block 3 was then held out while blocks 1--2 fitted the promoted v2
model. Holdout steady-speed RMSE was 0.490 rad/s positive and 0.607 rad/s
negative. COAST trajectory RMSE was 0.106/0.210 rad and BRAKE was 0.077/0.160
rad. The final all-block parameters and static-breakaway evidence are versioned
in `config/detached_arm_model/identified_v2.yaml`.

The coupled mapping multiplies the measured acceleration ratios by the same
`0.001072867 kg m2` reference inertia used by the audited detached equations,
then applies that generalized torque through the unchanged Furuta mass matrix.
It predicts attached-pendulum local gains of 6.009 and 6.404 rad/s2 per
volt-duty, versus independently measured 6.415 and 5.896. Agreement within
6.3% and 8.6% supports this effective-drive boundary without claiming that the
reference inertia is a separately measured complete drivetrain inertia.

The no-capture swing-up sweep now selects this v2 drive explicitly. Its legacy
10--35% authority grid reached only 0.77--1.36% of target pendulum energy and
no capture, confirming that the prior tuning depended on ideal drive authority.
An exploratory 60-case hybrid retuning grid at 40% duty produced no accepted
case. Four candidates did reach CAPTURE/BALANCE; the earliest captured at
8.555 s and remained balanced for 6.435 s, but finished 0.0209 rad (1.20
degrees) from upright versus the 1-degree acceptance bound. This is consistent
with uncompensated moving Coulomb loss/static breakaway near zero command.
Accordingly, the effective drive and optional Python/native estimator predictor
are promoted, but the historical hybrid profile is not silently relabeled v2.
The subsequent balance controller adds the identified equivalent moving-
Coulomb voltages after linear LQR feedback: 0.298 V positive and 0.452 V
negative. Physical duty still passes through the existing slew and saturation
limits. The observer receives only the equivalent linear voltage remaining
after compensation, so its input semantics continue to match its Coulomb-free
local design.

With that mapping, `hybrid_effective_v2.yaml` captures at 8.535 s and remains
in BALANCE for 6.435 s. Final upright error is 0.00466 rad (0.267 degrees) in
Python and 0.00634 rad (0.363 degrees) in native C++; peak modeled current is
0.802 A. Both pass the existing one-degree, five-second, and one-amp criteria.
Only one of the original 60 tuning candidates passes, and only 4/17 uncertainty
cases pass in either implementation. This is a nominal simulation success, not
yet a robust controller or authorization for another powered swing-up test.

The first physical effective-v2 run after rate-gate qualification was
accidentally truncated at 450 armed releases because the Python runner used a
wall-clock deadline equal to the native 15-control-second deadline. Blue IPC
and logging overhead made those durations inequivalent. The native daemon
continues to own the immutable 3,000-armed-release limit; the Python deadline
is now only a longer finite wall-clock failsafe.

The subsequent 1,970-sample trace reached the upright neighborhood repeatedly
without a fault. It entered CAPTURE for three isolated releases but never for
the required three consecutive releases. Two low reported rates (0.82 and
1.36 rad/s) were single-sample estimator dips surrounded by approximately
4--5 rad/s motion. Searching every three-release physical window inside the
15-degree angle and 5 rad/s arm-rate boundaries found a minimum required
pendulum-rate limit of 3.96 rad/s. Raising capture entry to 3.9--4.25 rad/s was
then tested in simulation; every tested handoff entered BALANCE and ultimately
FAULTed. The deployed 2.5/3.5 rad/s entry/exit limits are therefore retained.
Threshold relaxation alone cannot reconcile the evidence. The next design
slice must explicitly reduce pendulum energy before LQR handoff or add a
separate high-rate capture/braking controller, then pass simulation and native
parity before another powered attempt.

The first simulation-only capture-brake slice now implements that intermediate
phase. Inside 20 degrees of upright and below 10 rad/s pendulum rate, CAPTURE
requests a rate-proportional command with gain 0.005 duty/(rad/s), 20% maximum
duty, and 20 duty/s slew. It abandons the attempt outside the wider 80-degree,
16 rad/s, and 9 rad/s arm-rate envelope. Crucially, braking does not itself
authorize LQR: the original 2.5 rad/s entry boundary must still hold for three
consecutive releases. In nominal effective-v2 simulation the candidate first
enters braking at 7.925 s, re-enters at 8.505 s with 3.71 rad/s estimated rate,
reduces that rate to 1.82 rad/s in 40 ms, enters BALANCE at 8.545 s, and remains
balanced. Python and native C++ produce the same accepted result. This is still
simulation evidence; physical use requires complete regression and an updated
bounded runtime build.

The first physical trial completed all 3,000 armed releases with zero runtime
faults. CAPTURE occupied 831 releases across 27 attempts and never reached
BALANCE; peak pendulum rate was 27.03 rad/s. The estimator remained coherent
with zero innovation rejections. Pendulum-only energy decreased by about
0.010 J per CAPTURE interval on average, so the command did remove energy.
The first attempt entered about 19 degrees from upright at 2.16 rad/s with
0.1934 J, slightly below the 0.1963 J upright target. It smoothly reversed
about 16--17 degrees short of upright. Later attempts entered with excess
energy and removed it, but leaving the local 80-degree CAPTURE envelope returned
to SWING_UP, whose 3x far-angle target pumped energy back into the mechanism.
Capture braking is therefore disabled in the compiled physical profile. The
next design must persistently regulate target energy across an orbit and reserve
the narrow angle/rate dwell solely for LQR handoff; a local pendulum-rate brake
is not a sufficient controller for this non-collocated plant.

A simulation-only persistent-energy prototype was evaluated next. Gains from
0.1 to 2.0 reached low-rate dwell in several cases, but every LQR handoff
eventually faulted; tightening handoff from 15 to 5--12.5 degrees either never
reached BALANCE or still faulted. That architecture is rejected in its current
form. Reanalysis of the physical first attempt identified a narrower defect:
the local brake admitted a 0.1934 J state below the 0.1963 J upright target.
Adding an explicit minimum pendulum-energy gate of 1.0 times target prevents
that premature reversal. In the nominal model, minimum-energy scales 1.0--1.1
and gains 0.003--0.01 all remain balanced. The selected existing 0.005 gain and
1.0 energy gate enter CAPTURE at 8.495 s and BALANCE at 8.545 s with matching
Python/native results. Exact replay skips the measured below-target first
attempt while retaining later above-target admissions. After regression, this
energy-gated candidate is enabled in the bounded physical profile for the next
attended qualification run.

That run achieved a genuine handoff at 6.03 degrees upright error, -0.23 rad/s
pendulum rate, and 0.11 rad/s arm rate. LQR then requested -10%, -20%, -30%,
and -40%; measured pendulum rate reversed and grew to +9.20 rad/s in 20 ms,
crossing the local angle boundary and faulting. This initially suggested that
the installed pendulum coordinate was reflected relative to the canonical
observer/LQR state. An explicit +/-1 measurement transform was introduced and
the physical profile initially selected -1. Later handoffs below distinguish
position and rate polarity and supersede that whole-coordinate hypothesis.
First qualification limited physical BALANCE to 20% duty and 10 duty/s slew;
swing-up and capture authority were unchanged.

The first run with that reflected LQR configuration never reached BALANCE, so
it does not yet qualify the sign correction. During SWING_UP at 40% duty, the
pendulum ADC coherently reversed on the central electrical track: counts moved
from 2273 through 2346 to 2208 and then remained near 2060--2211. The nonlinear
model instead predicted continued rotation. Its innovation consequently grew
from 0.179 to 0.812 rad while the gate grew from 0.174 to 0.276 rad, exhausting
the 20-sample rejection budget. This was neither an endpoint dead-zone event
nor a modulo wrap; it was a model-prediction error at a physical reversal.

The estimator now applies its existing six-sample bounded reacquisition test
proactively to mutually coherent central-track readings. Step, recovered-rate,
endpoint-guard, and 0.5-rad pre-wrap prediction-neighborhood limits are
unchanged. Ordinary accepted corrections clear partial candidates, and
endpoint/dead-zone policy is unchanged. Full native replay of the 568 raw
samples from the failed run reanchors at control tick 1157, accepts every
remaining sample through tick 1171, and finishes prediction-valid with zero
consecutive rejections. A Python/native parity regression covers this
pre-timeout reanchor. The reflected LQR still requires a new physical test.

That repeat reached CAPTURE for nine releases and BALANCE for 38 releases
(190 ms) with no estimator rejection. Handoff occurred 11.6 degrees from
upright at -1.41 rad/s pendulum rate and 0.16 rad/s arm rate. Reflected LQR
output ramped positive to the qualification limit of 20%; the upright error
initially improved to about 8 degrees and the pendulum rate approached zero.
The command remained saturated, however, and gravity then carried the mechanism
through the 25-degree local exit boundary. This response physically supports
the corrected direction but shows that the deliberately reduced 20% authority
is insufficient for this measured handoff.

An initial characterized-model replay repeated the observer's zero-rate
handoff assumption and appeared to require more authority. The next physical
run exposed why that conclusion was misleading. It entered BALANCE only 2.7
degrees from upright at -1.74 rad/s, yet the observer initialized both rates to
zero. It therefore requested +10% rather than accounting for the qualified
incoming motion, reversed short of upright, and exited after 35 ms. A separate
runtime limiter also capped the controller's provisional 45% request at 40%,
but authority was not the primary defect.

The balance observer now seeds its rate states once from valid estimator rates
at handoff. The then-current whole-coordinate mapping applied the same
physical-to-canonical pendulum sign transform as position. Later releases remain
position-observer driven. Counterfactual replay
of the exact handoff changes the first request from +10% to -10%. A local
characterized-plant run from that measured state remains balanced for three
seconds with the existing 40% cap and 20 duty/s slew, with 0.719 A provisional
peak modeled current. The proposed 45% promotion is therefore withdrawn;
swing-up, balance, capture, and runtime output all retain the 40% envelope.
This replay is controller-selection evidence, not a current-limit measurement.

The first rate-aware powered run then completed all 3,000 armed releases with
zero faults, zero estimator rejections, and no BALANCE entry. It spent 901
releases in CAPTURE. Within the 15-degree angle and 5 rad/s arm-rate envelope,
the best coherent three-release window required a 4.824 rad/s pendulum-rate
limit; no sample reached the retained 2.5 rad/s boundary. Thus the run validates
the bounded lifecycle and estimator but cannot physically qualify rate-aware
LQR because the conservative dwell never handed off.

The earlier 3.9--4.25 rad/s threshold rejection predated rate-aware observer
initialization and is no longer applicable. With measured-rate seeding, native
nominal simulation remains balanced for entry thresholds from 2.5 through 5.5
rad/s. The selected 5.0 rad/s entry and 6.0 rad/s exit admit multiple coherent
windows in the new physical trace, retain the three-release dwell, and improve
the existing fixed uncertainty sweep from 4/17 to 5/17 accepted cases with
exact Python/native agreement. Robustness is still limited; this change only
qualifies the next bounded attended handoff attempt.

That attempt handed off at -4.23 degrees and -4.29 rad/s. Whole-coordinate
reflection seeded +4.29 rad/s internally and requested -10%, ramping to -40%.
The measured pendulum accelerated farther negative and crossed the 25-degree
exit after 65 ms. This suggested an interim mapping that kept the observer and
rate in the measured coordinate but negated only pendulum-position gain. The
next opposite-direction handoff below disproves that position-gain conclusion;
it remains useful history showing why one-sided handoff evidence was
insufficient.

The first separated-polarity run handed off at +2.23 degrees and -4.45 rad/s.
Positive duty reduced the magnitude to about 2.1 rad/s, extending BALANCE from
65 to 150 ms and confirming both corrected polarities. The nominal gain ratio
then reduced duty before velocity crossed zero; the mechanism continued past
the -25-degree exit. Counterfactual replay shows that multiplying only the
pendulum-rate feedback gain by 1.15 is the smallest tested change that retains
near-maximum positive braking across the recorded local trajectory. The next
bounded slice applies that 15% damping-gain increase without changing the 40%
duty cap, 20 duty/s slew, or any handoff/exit boundary.

The damping-gain run supplied the missing opposite-direction evidence. It
handed off at -11.69 degrees and +3.96 rad/s. Negative duty successfully reduced
rate through zero, but the reversed position gain held -40% afterward, drove
rate negative, and exited after 130 ms. Nominal position polarity replay instead
slews from negative braking through zero to positive recovery as measured rate
reverses. The physical profile therefore restores the designed pendulum-
position gain, retains raw-coordinate rate seeding and the 1.15 rate-gain
multiplier, and adds regression cases for both handoff directions. This is the
first mapping consistent with both observed reversal directions.

The resulting attended run achieved the first sustained physical swing-up,
capture, and balance. Handoff occurred at -11.67 degrees, +4.32 rad/s pendulum
rate, and +0.89 rad/s arm rate. BALANCE then remained active for all remaining
2,253 releases (11.265 s) until the fixed 3,000-release experiment deadline,
with zero faults, aborts, estimator rejections, or skipped releases. Final
upright error was -0.45 degrees and final pendulum rate was -0.021 rad/s. Over
the final second, upright-error RMS was 1.76 degrees, peak error was 4.08
degrees, and RMS duty was 15.1%. Balance used 40% peak duty but was saturated
for only 0.84% of balance releases. Peak arm excursion from the captured
reference was 0.592 rad and final excursion was 0.217 rad. Balance-time battery
telemetry ranged from 6.945 to 8.304 V.

This qualifies the complete bounded physical control path for the tested
configuration. It does not yet establish robustness, current margin, restart
behavior after disturbances, or performance across battery state and model
uncertainty. Preserve this log as the baseline before further tuning.

An immediate unchanged repeat confirmed reproducibility across the opposite
handoff direction. It entered at +12.36 degrees and -3.04 rad/s, remained in
BALANCE for the final 11.780 s through the experiment deadline, and ended at
+1.37 degrees and -0.71 rad/s without aborting. Final-second RMS/peak error was
1.86/5.43 degrees and RMS duty was 15.0%. The estimator recorded at most one
consecutive rejection and never lost validity.

#### 6.1 Powered-balance oscillation baseline

Frequency analysis of the final ten seconds of both successful runs identifies
one repeatable fast mode. Pendulum position, estimated pendulum rate, arm rate,
and applied duty all have their strongest component near 4.4 Hz. Pendulum-angle
RMS over those detrended windows was 1.38 and 1.72 degrees; duty RMS was 14.4%
and 16.1%. In contrast, the strongest arm-position components were below 0.7 Hz.
The fast upright wobble and slow arm-reference drift are therefore distinct
control problems. The shared fast component in measured position and duty is
not consistent with isolated ADC noise; it is evidence of a closed-loop limit
cycle or lightly damped local mode involving rate feedback, actuation, and
unmodeled friction/backlash.

The result is reproducible with `pixi run powered-balance-analysis LOG...`; the
machine-readable local report is written to
`results/powered-balance-baseline-20261225/spectrum.json`. This analysis removes
only a fitted linear trend and uses a Hann-windowed FFT above 0.15 Hz.

A nominal simulation-only sweep of the pendulum-rate gain multiplier from 0.75
through 1.25 remained balanced in every tested case. It predicted the lowest
steady angle RMS at 0.75--0.85, while the deployed 1.15 multiplier had been
required by physical capture braking and produced the smallest final simulated
error. Because the current plant model does not reproduce the measured
closed-loop trajectories, this sweep does not authorize a gain change. The
next bounded tuning candidate should preserve 1.15 during handoff and test a
configurable reduction after a short, explicitly logged BALANCE settling
interval. Compare unchanged and reduced steady gains using upright RMS, peak
error, duty RMS, saturation fraction, arm drift, and the 4.4 Hz spectral peak;
do not simultaneously change observer covariance or friction compensation.

That candidate is now implemented identically in the Python and native C++
controllers. The deployed profile holds the 1.15 capture multiplier for 0.75 s,
then linearly ramps it to 0.85 over 0.75 s; all other gains, observer matrices,
compensation, limits, and authority remain unchanged. The continuous ramp
avoids introducing a motor-command step. In nominal characterized simulation,
both implementations retain the same 8.525 s balance entry and pass acceptance.
Over the final five seconds, native upright-error RMS improves from 0.328 to
0.278 degrees (15%), while duty RMS changes from 6.83% to 6.97%. Python reports
the same staged RMS within 0.002 degree. Because simulation does not reproduce
the hardware's 4.4 Hz amplitude, this is a bounded hardware A/B candidate, not
evidence that physical balance has already improved.

The first staged-gain attempts used a freshly charged pack. Zero-command
samples measured approximately 8.19--8.24 V, versus about 7.67 V in the two
successful baseline runs. Brief 8.89 V values occurred during driven motion
and are consistent with regenerative transients rather than resting 2S voltage.
Because swing-up previously commanded raw duty, the fresh pack applied roughly
7% more voltage at the same control output. One attempt handed off at 4.87
rad/s and left BALANCE after 135 ms; another accumulated 465 CAPTURE releases
without completing the three-release dwell. Neither reached the 0.75 s point
where staged steady-state gain begins, so neither evaluates that change.

The shared final output limiter now interprets controller duty at the 7.4 V
design bus and applies `duty_physical = duty_design * 7.4 / battery_v` before
the unchanged physical 40% magnitude and 20 duty/s slew limits. Missing or
out-of-range battery data returns STANDBY. The nonlinear estimator separately
uses measured bus voltage with the duty actually applied, preserving causal
prediction. Simulation uses the same final conversion: nominal cases from
7.4 through 8.5 V retain identical 8.495/8.525 s capture/balance timing, while
peak physical duty falls from 40.0% at 7.4 V to 34.8% at 8.5 V. This makes the
next powered repeat a voltage-normalization qualification before judging the
staged steady-state gain.

That normalized repeat handed off at +9.48 degrees and -2.02 rad/s, then
exercised the complete 0.75 s hold and 0.75 s ramp. The 0.85 steady multiplier
did not improve the physical result: balance lasted 9.50 s before crossing the
25-degree exit, the dominant oscillation shifted from approximately 4.4 to
3.58 Hz, and duty RMS rose to 19.5% over the balance interval. During the final
2.4 s, upright-error RMS increased to 3.36 degrees and arm displacement grew to
1.01 rad. The profile therefore withdraws the 0.85 schedule and restores the
qualified continuous 1.15 multiplier. The next run qualifies voltage
normalization alone; it must not be described as a steady-gain improvement.

The isolated normalization run retained 1.15 continuously and completed all
3,000 armed releases with zero faults or skipped deadlines. It handed off at
-13.11 degrees, +2.56 rad/s pendulum rate, and +0.69 rad/s arm rate, then
remained in BALANCE for the final 11.555 s. Zero-duty battery samples had an
8.16 V median; the final limiter reduced peak physical duty to 38.9% while
preserving the controller's design-bus voltage request. Final-second upright
RMS was 1.59 degrees, peak error was 5.11 degrees, and duty RMS was 14.1%, all
comparable to or slightly better than the two original 7.7 V baseline runs
(1.76/1.89 degree RMS and 14.9/15.2% duty RMS). The strongest fast component
was 3.90 Hz with 0.78-degree amplitude, versus 4.38/4.39 Hz and 0.88/0.73 degree
in the baselines. This qualifies live-bus normalization across the observed
fresh-pack condition; it does not yet demonstrate a material reduction of the
fast balance oscillation.

The next diagnostic runtime records the internal local-balance observer state,
all four signed `-Kx` voltage contributions, the unconstrained requested
voltage, the controller-local clipped linear voltage, and signed Coulomb
compensation on every BALANCE release. These are read-only copies taken after
the allocation-free control step; they do not alter feedback, limits, or motor
output. `powered-balance-analysis` includes these optional fields when present
while remaining compatible with the two original baseline logs. A new powered
run should use the unchanged normalized 1.15 profile and identify which voltage
term owns the approximately 4 Hz spectral peak before another gain change.

The diagnostic run completed all 3,000 armed releases with zero faults or
skips and remained in BALANCE for 11.595 s. At the dominant 3.20 Hz component,
the arm-rate and pendulum-rate feedback amplitudes were 1.54 and 1.70 V but
were approximately 174 degrees apart, so they largely canceled. Pendulum-
position feedback was 0.73 V; the resulting net linear request was only 0.42 V.
This directly explains why reducing only pendulum-rate gain was harmful: it
destroyed a coupled cancellation rather than simply reducing loop activity.

The direction-switched moving-Coulomb compensation was active on every BALANCE
sample and contributed 0.18 V at 3.20 Hz, nearly in phase with the net request.
Linear-voltage clipping occurred on only 0.95% of BALANCE releases, ruling out
saturation as the primary source. The next bounded candidate should therefore
leave all four LQR gains unchanged and replace the command-sign discontinuity
with a velocity-aware smooth compensation taper near zero arm speed. Simulation
and logged-input counterfactual analysis must select the taper before hardware;
do not infer that compensation can simply be deleted from this one trace.

Three unchanged voltage-normalized repeats subsequently handed off at -4.06,
-4.17, and -4.69 rad/s and left BALANCE after 350, 410, and 245 ms. All exits
were clean 25-degree local-boundary aborts without runtime, estimator, or timing
faults. The successful normalized run entered at -2.24 rad/s, and the earlier
opposite-direction baseline succeeded at -3.04 rad/s. The maintained profile
therefore tightens only the capture-entry pendulum-rate boundary from 5.0 to
3.5 rad/s. Its three-release dwell, 6.0 rad/s exit hysteresis, pre-capture
brake, LQR, friction compensation, and output limits are unchanged. Nominal
capture remains at 8.525 s, and the fixed uncertainty suite remains 5/17
accepted, matching the prior threshold. This is an empirical region-of-
attraction correction, not a balance-gain change.

The first 3.5 rad/s qualification run completed all 3,000 armed releases with
zero faults or skips. It handed off at +12.94 degrees, -2.19 rad/s pendulum
rate, and -0.48 rad/s arm rate, then remained in BALANCE for the final 11.575 s.
Final-second upright RMS/peak error was 2.26/5.28 degrees and duty RMS was
15.8%. These are inside the range of the unchanged normalized diagnostic runs.
The strongest fast pendulum component was 2.60 Hz with 0.86-degree amplitude;
successful unchanged runs have ranged from 2.60 to 3.90 Hz, so the earlier
description of a fixed approximately 4 Hz mode is too narrow. The tighter
boundary is physically qualified for one run and rejected all three recently
observed unrecoverable 4.06--4.69 rad/s entries by construction. Repeatability
across both handoff directions remains desirable, but no further capture
loosening is justified.

Two further unchanged repeats also completed all 3,000 releases and sustained
BALANCE for the final 11.570 s with zero faults or skips. Their handoffs were
+14.11 degrees/-1.29 rad/s and +12.71 degrees/-2.54 rad/s. Final-second
upright RMS was 1.62 and 1.58 degrees, peak error was 3.29 and 4.32 degrees,
and duty RMS was 12.7% and 13.7%. The strongest fast components were 3.50 and
3.70 Hz with 0.75 and 0.76-degree amplitude. Together with the first tightened-
boundary run, this gives three consecutive full-duration successes and
qualifies the 3.5 rad/s entry for the observed handoff direction. An eventual
opposite-direction repeat remains useful, but is not required before proceeding
with offline smooth-compensation design.

The next two tightened-boundary runs completed their full armed deadlines with
zero faults or skips but never entered BALANCE. They accumulated 880 and 862
CAPTURE releases, respectively, without forming a coherent three-release
window below 3.5 rad/s. The observed tightened-boundary qualification set is
therefore three sustained-balance successes and two safe no-handoff outcomes.
This is preferable to the former repeated high-rate handoff and immediate
balance loss, but capture probability is not yet satisfactory. Do not loosen
the boundary again; retune the existing pre-capture braking action to deliver
more crossings below the qualified rate before pursuing balance-compensation
tuning.

Offline analysis of the three full no-handoff traces found 26 CAPTURE segments
per run, with median segment lengths of 32--33 releases. Existing requested
braking was only 4.8--5.1% median and 7.7--7.9% maximum; neither the 20% cap nor
20 duty/s slew bound was active. The nonlinear model cannot rank gain/cap/slew:
all 36 tested combinations produced the same nominal capture timing. Physical
evidence therefore supports changing only the active parameter. The next
bounded profile increases capture-brake gain from 0.005 to 0.0075 while leaving
its 20% cap, slew, entry/exit boundaries, balance law, and output limits fixed.
This raises the maximum command implied by retained traces to roughly 12%
before bus normalization. The fixed uncertainty suite improves from 5/17 to
6/17 accepted cases, adding the release-disturbance case without losing an
existing pass. Hardware validation must still treat this as an empirical
capture-probability experiment, not a model-qualified optimum.

The first 0.0075 hardware trial completed its full deadline with zero faults or
skips but did not hand off. It produced 24 CAPTURE segments and 679 CAPTURE
releases, with 8.0% median and 11.9% maximum requested braking. The minimum
observed absolute pendulum rate in CAPTURE was 3.705 rad/s, just outside the
3.5 rad/s entry boundary. One stochastic swing-up trial cannot establish
whether capture probability improved; repeat the unchanged candidate before
raising gain again. The 20% cap remains inactive.

The unchanged repeat handed off at +12.52 degrees, -2.53 rad/s pendulum rate,
and -0.59 rad/s arm rate, then sustained BALANCE for the final 11.610 s with
zero faults or skips. Final-second upright RMS/peak error was 1.93/5.04 degrees
and duty RMS was 13.4%. The initial 0.0075 sample is therefore one full-duration
success and one safe no-handoff run. This is consistent with adequate braking
authority but is too small a sample to claim a capture-probability improvement
over the earlier 3/7 result.

The third unchanged 0.0075 trial also succeeded. It handed off at +12.94
degrees, -2.29 rad/s pendulum rate, and -0.14 rad/s arm rate, then sustained
BALANCE for 11.580 s. Final-second upright RMS/peak error was 1.39/4.55 degrees
and duty RMS was 13.4%, with zero faults or skips. The candidate's observed
sample is now two full-duration successes and one safe no-handoff result.

The fourth 0.0075 trial handed off at +2.00 degrees, -2.86 rad/s pendulum rate,
and -0.21 rad/s arm rate but crossed the -25-degree balance boundary after 220
ms. It had zero runtime faults or skips; the terminal state was the ordinary
controller-local balance abort. This state lies inside the tightened admission
window, showing that pendulum rate alone does not completely describe the
physical region of attraction. The candidate sample is now two successes, one
safe no-handoff, and one admitted-but-unrecovered handoff. Preserve this trace
for observer-state/voltage-term comparison before declaring the stronger brake
an improvement.

The fifth 0.0075 trial completed all 3,000 releases without faults or skips but
did not hand off, accumulating 856 CAPTURE releases. The candidate sample is
therefore two sustained successes, two safe no-handoff outcomes, and one
admitted-but-unrecovered handoff. Its observed success fraction is not better
than the prior 0.005 sample. Stop accumulating identical trials and compare the
failed and successful diagnostic states before selecting another brake law.

The repeated no-handoff traces also show why another proportional-brake gain
sweep is low value. Each full run contained about 26 powered upright crossings,
typically near 9--10 rad/s, and swing-up restored energy after every local
CAPTURE exit. Motor cutoff at the deadline visibly allowed passive motion toward
the capture region. The next candidate therefore latches a true bridge-COAST
CAPTURE after the existing broad, energy-qualified entry. It ignores only the
former 80-degree angle exit while preserving 35 rad/s pendulum and 15 rad/s arm
passive-coast safety limits, tests the unchanged 3.5 rad/s/three-release handoff on
subsequent crossings, and returns to SWING_UP after three seconds if no handoff
occurs. Qualification must first verify native/Python parity, exact COAST output,
angle-exit latching, velocity-limit return, and timeout return. Hardware trials
should then compare handoff rate and outcome with the recorded 0.0075 sample;
they should not be interpreted as a balance-gain experiment.

The first coast trial handed off after only six releases: rate fell from -3.67
to -2.69 rad/s and BALANCE then ran for 11.57 seconds. The unchanged repeat did
not hand off. It entered coast near -5.44 rad/s, accelerated through bottom,
and crossed the inherited 16 rad/s active-brake exit about 0.18--0.32 seconds
later. This repeated roughly two dozen times and restored swing-up drive before
a passive revolution could finish. The correction separates coast safety from
brake hysteresis: passive CAPTURE now permits the already qualified 35 rad/s
pendulum and 15 rad/s arm bounds while retaining the three-second timeout.

The corrected full-rotation trial entered a three-second COAST at -6.90 rad/s,
timed out without a handoff, resumed swing-up, and entered COAST again. The
second passive interval handed off at +2.55 degrees, -2.92 rad/s pendulum rate,
and -0.45 rad/s arm rate. BALANCE crossed -25.48 degrees after 230 ms. This
nearly duplicates the earlier failed +2.00-degree/-2.86-rad/s handoff and shows
that independent angle/rate limits do not describe the physical basin.

Across comparable retained traces, sustained handoffs had 71--191 ms of
directional angle/rate lead before upright; recent failed handoffs had 12--39
ms. The next bounded candidate requires at least 60 ms: wrapped error and rate
must point toward upright, and remaining absolute angle must exceed 0.060 times
absolute rate. This leaves 11 ms margin below the smallest observed success,
is symmetric for both rotation directions, and retains the three-release dwell.

### Short-horizon capture-model validation

`pixi run capture-model-validation <powered-log>...` performs rolling local
validation for capture-control design. Every 100 ms it resets the maintained
nonlinear Furuta plant to the logged four-state estimate, replays the exact
subsequent bridge mode, duty, and measured battery voltage at 200 Hz, integrates
at 4 kHz, and compares 50, 100, 200, 300, and 500 ms predictions. Windows may
not cross a controller-phase transition, and pre-armed zero-voltage lifecycle
records are excluded. This reset-at-each-window design measures local model
quality rather than compounding an earlier chaotic trajectory error.

The three phase-aware coast qualification runs produced the following aggregate
pendulum prediction RMSE. Values are angle in radians / rate in rad/s:

| Phase | 50 ms | 100 ms | 200 ms | 300 ms | 500 ms |
|---|---:|---:|---:|---:|---:|
| COAST | 0.162 / 2.217 | 0.204 / 2.475 | 0.320 / 2.449 | 0.387 / 2.684 | 0.372 / 4.007 |
| SWING_UP | 0.100 / 1.577 | 0.161 / 1.870 | 0.244 / 2.360 | 0.404 / 3.143 | 0.616 / 5.350 |

The final run was held out from the first two-run development subset. At 100 ms
its COAST error was 0.265 rad / 3.080 rad/s, versus 0.102 / 1.567 on development;
SWING_UP was 0.117 / 1.646 versus 0.184 / 2.004. The poor and nonuniform COAST
generalization is especially important: a capture optimizer cannot presently
trust the predicted upright-crossing state even over 100 ms. Existing data are
sufficient to falsify the current model for MPC, but not to verify it.

Before implementing powered MPC, fit and hold out the coupled short-horizon
response rather than retuning the already characterized restrained-pendulum
decay in isolation. Highest-priority candidates are effective coupled arm
inertia, arm-pendulum coupling scale, moving arm losses in COAST and DRIVE, and
pendulum loss under moving-base conditions. Fit COAST first because it removes
motor forcing from the ambiguity, then fit signed driven residuals. Acceptance
should be stated in terminal capture variables; an initial target is no more
than 0.035 rad pendulum-angle and 0.5 rad/s pendulum-rate RMSE at 100 ms on held-
out runs. Longer horizons may remain less accurate because a receding-horizon
controller will re-estimate every 5 ms.

`pixi run capture-model-fit <development-logs> --holdout <holdout-logs>` applies
that split to passive COAST first. The initial constrained fit used positive
0.25--4.0 scale factors for effective arm inertia, pendulum pivot inertia,
pendulum Coulomb loss, arm coast decay, and arm coast Coulomb loss. On 25
development windows it reduced 100-ms pendulum error from 0.104 rad / 1.767
rad/s to 0.053 / 1.423. On 29 then-held-out validation windows, however, error changed
only from 0.306 / 2.765 to 0.287 / 2.724. Arm inertia fitted to 2.02 times nominal,
pendulum inertia to 1.04, while all three loss scales saturated at their 4.0
upper bounds. This fit is rejected: boundary saturation plus negligible holdout
improvement indicates missing or state-dependent coupled dynamics, not a
transferable correction to the five selected constants. Do not update the
maintained plant profile from these values.

The next identification experiment should deliberately sample passive rotation
at repeatable initial states and record multiple complete coast revolutions.
It must span both rotation directions and several energy bands, with runs
allocated in advance to fitting and validation. A future separately collected run
must be reserved as an untouched holdout. This distinguishes direction-
dependent moving-base losses from estimator initialization and run-to-run
mechanical variation. If those data remain non-transferable under the reduced
Furuta structure, introduce an empirically identified local discrete dynamics
model for capture rather than adding more unconstrained physical scale factors.

The deployable `capture-coast-identification-v1` profile implements this data
slice without changing the ordinary balance profile. It uses the qualified v2
swing-up and all existing safety limits, enters true COAST through the same
energy-qualified broad boundary, disables BALANCE with an unreachable dwell,
extends each coast observation to eight seconds, and ends after 6,000 armed
releases (30 control-seconds). Run it with:

```bash
pixi run remote-capture-coast-identification --execute
```

The command retains the Mac sound and Blue-local three-second countdown. Bin
each coast release afterward by initial rotation direction and initial excess
energy. Assign complete runs—not correlated rolling windows—to development or
validation. Collect at least two development runs and one validation run, and
continue only if both directions and at least three energy bands are covered.
If natural swing-up does not cover that matrix, add explicit direction/energy
targeting before gathering more identical traces.

The first v1 development run completed 6,000 armed releases with zero faults or
skips. It produced three COAST entries at energy scales 1.019, 1.049, and 1.036;
all had negative pendulum rate. Two coast intervals reached eight seconds and
the deadline truncated the third at 3.785 seconds. This is useful same-region
data but fails the planned direction/energy coverage, so no second v1 run is
authorized. The immutable v2 schedule is
`config/experiments/capture_coast_identification_v2.yaml`: six fixed shuffled
conditions cross both directions with 1.02, 1.10, and 1.20 target-energy scales.
Each complete run covers every condition once; the first two run identities are
development and the third is validation. These outcomes have now been inspected,
so none of the three may be relabeled as an untouched holdout. The next controller slice must track the
scheduled condition explicitly, shape energy to its selected band, establish
the selected rotation direction, emit five seconds of true COAST, and only then
advance. Post-hoc inference of a desired condition from the observed release is
not acceptable.

The first scheduled-v2 attempt completed 12,000 releases without faults but
produced no COAST entry: its initial positive-direction condition was never
physically reached. This is a valid rejected admission, not usable model data.
The fixed order now begins with the empirically natural negative direction. Its
five-second coast should remove enough rotational energy for the following
signed startup to establish the positive condition; measured release direction
remains the admission authority.

The reordered attempt also completed cleanly but never approached within 20
degrees of upright. Its implementation had applied the scheduled 1.10 scale to
both near and far energy targets, replacing the physically qualified 3.0 far
target and preventing full swing-up. The correction retains 3.0 while far from
upright and applies the scheduled scale only inside the existing 30-degree
transition. No coast data from either rejected attempt enter identification.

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

The first attached-pendulum test of the production-shaped supervised position
runtime used a 2 degree out-and-back target, 4% directional breakaway support,
a 5% absolute duty cap, and a 0.5 duty/s slew cap. Its 452 armed samples
completed without controller abort, runtime fault, unsafe bridge intent, or
dropped telemetry. Applied duty peaked at 4.643%; battery telemetry remained
at or above 7.564 V. The E1 encoder stayed at -3215 counts for the entire run,
so this is a valid zero-motion/below-breakaway result rather than a successful
position excursion. Replay of the powered record also exposed and corrected a
host verifier defect: model-based replay must feed applied action from release
`k` into prediction for release `k+1`, and slew must use the fixed 5 ms control
release interval rather than jittery ADC acquisition timestamps. Corrected
native/Python estimator disagreement is at most 1.25e-8 for this record.

A battery-confirmed repetition of that 5% profile again held the encoder at
-3215 counts, with 7.578--7.970 V observed at the battery channel. Two more
aggressive profiles then showed why an authority cap alone was insufficient.
The 12.5%-cap/0.5 duty/s run reached only 8.205% applied duty, and the initial
15%-cap/1.0 duty/s run reached only 8.730%; neither moved the encoder. Combined
PD output had been selecting breakaway direction, so model-predicted velocity
could reverse or cancel the boost despite a stationary encoder.

Breakaway direction now follows unresolved position error independently of
velocity damping. A first run with that correction reached 11.414% but still
did not move because predicted velocity continued subtracting from active
static-friction effort. Active breakaway mode now uses position-proportional
effort plus the directional boost and resumes full PD damping after two encoder
counts of travel. The resulting run reached 13.101%, moved one encoder count
(0.333 degrees), and returned exactly to its starting count. Its 452 armed
samples completed without abort or fault; battery telemetry covered
7.428--8.076 V and native/Python replay differed by at most 1.06e-8. This is a
control-path breakthrough but not yet a useful multi-count position excursion.

The subsequent v4 profile raised active breakaway effort to the existing 15%
cap without changing its 1.0 duty/s slew, two-count release, or 1 rad/s abort.
It held at least 14.9% for 0.845 s but again moved only one encoder count before
returning exactly to -3215. The run completed without fault or abort, battery
telemetry covered 7.278--7.757 V, and replay error remained below 9.49e-9. The
current attached mechanism therefore has position-dependent or intermittent
static breakaway above 15%; further useful testing should use the already
exercised 20% attached-pendulum authority rather than lengthening a 15% hold.

The v5 profile used that 20% breakaway authority with the same 1.0 duty/s slew,
two-count release, and 1 rad/s abort. It reached exactly two encoder counts
(0.667 degrees) and returned to its starting count without fault or abort;
battery telemetry covered 7.336--7.646 V. However, the nonlinear estimator
reported up to 0.922 rad/s while raw E1 required approximately 0.4 s to advance
those two counts. Its model-predicted arm motion can therefore release or
re-arm static-friction support independently of encoder-confirmed motion. More
duty is not the next step: supervised low-speed position control needs an
encoder-anchored arm position/velocity path while the nonlinear estimator
continues to provide pendulum state.

V6 composes those paths explicitly: nonlinear prediction/correction remains
responsible for pendulum state, while E1 count differences provide relative arm
position and an 8 Hz filtered finite-difference velocity. With the same 20%
authority as v5, the attached mechanism reached 9 counts (3.0 degrees) for its
2-degree target at 0.593 rad/s measured-filtered peak speed. It completed with
no fault or abort and battery telemetry of 7.951--8.482 V. Native/Python replay
agreed within 1.12e-8. The final arm position remained 3 counts (1.0 degree)
from its reference because the runtime stopped only 0.25 s after entering HOLD
while stick-slip corrections were still active. The next evaluation should
extend HOLD observation before changing authority or feedback gains.

V7 changed only automatic termination, extending returned-reference HOLD from
0.25 to 1.5 s. Its first attempt safely latched a deadline fault when Linux
lateness reached 132 ms against the unchanged 100 ms tolerance. That exposed
two evidence-handling defects: the daemon did not terminate automatically on a
runtime fault, and replay could accept an earlier completion flag without
rejecting later fault samples. Both paths now fail the experiment explicitly.
A second attempt terminated on temporary loss of nonlinear pendulum validity.
Because this bounded controller consumes only encoder-anchored arm state, its
safety policy now requires arm position/velocity while continuing to log raw
and estimated pendulum channels for analysis.

The corrected V7 run completed 702 armed samples with no fault, abort, or unsafe
intent. Arm travel covered -9 to +11 counts relative to startup, with a peak
absolute excursion of 11 counts (3.667 degrees) and 0.738 rad/s peak filtered
encoder speed. During 300 HOLD samples the arm stayed within a two-count band
and finished exactly at its captured reference. Battery telemetry covered
7.733--8.250 V, applied duty remained within 20%, and replay disagreement was
below 1.18e-7. The prior one-degree terminal error was therefore insufficient
observation time, not a persistent position offset; remaining work is reducing
stick-slip overshoot and HOLD chatter before scaling the excitation.

V8 tested the final focused servo refinement: release breakaway after one E1
count and treat a one-count error as settled, with all authority and timing
unchanged. It reduced peak excursion from 11 to 10 counts, peak applied duty
from 20% to 15.413%, and peak speed from 0.738 to 0.668 rad/s. However, it was
unable to return against the attached pendulum load: HOLD varied across three
counts and finished 9 counts (3.0 degrees) from reference despite no runtime
fault or controller abort. The one-count kick moves the arm briefly but releases
before overcoming coupled restoring load. V8 is rejected; V7's two-count
release and extended HOLD remain the qualified supervised position baseline.
Further work moves to controlled pendulum excitation rather than optimizing a
standalone arm-position servo.

The first controlled coupled-excitation candidate initially considered 5- and
3-degree targets, but both crossed the 1 rad/s modeled arm-speed abort under
the characterized stick-slip model and were not promoted to hardware. A small
simulation sweep selected the non-monotonic safe point at 2.5 degrees for v9,
retaining v7's two-count release, 20% cap, and 1.5 s HOLD. Replay reporting was
extended to count pendulum-valid/invalid samples, validity recoveries, raw ADC
range, and adjacent ADC jumps greater than 1000 counts.

The physical v9 run completed 702 armed samples without fault or abort. The arm
peaked at 9 counts (3.0 degrees), reached 0.510 rad/s filtered speed and 17.186%
applied duty, then returned exactly to reference with zero count variation over
HOLD. Battery telemetry covered 7.317--7.936 V. Pendulum ADC covered 3902--4006
counts and the valid estimated pendulum span was 7.14 degrees. Every armed
pendulum estimate remained valid, with zero validity recoveries and zero large
ADC jumps. This is the clean small-amplitude coupled-excitation baseline for
scaling pendulum energy and testing estimator behavior nearer the dead zone.

The next compound experiment uses one native executable with a strict allowlist
of signed 2.5, 3, 4, and 5 degree targets. Its deterministic plan first runs an
ascending qualification ladder, then permits two seeded randomized blocks only
if every qualification passes. A motor-disabled supervised sensor daemon checks
one second of raw encoder stability, quiet downward ADC, and battery bounds
after a 10 s inter-trial pause. The runner stops on any settling failure, native
fault, controller abort, incomplete HOLD, or dropped record. Raw encoder
stability is authoritative for admission because the nonlinear estimator can
predict nonzero arm velocity while E1 is stationary.

The first ladder qualified both signs at 2.5, 3, and 4 degrees; all six trials
returned exactly to their captured arm count. Peak measured-filtered arm speed
ranged from 0.510 to 0.835 rad/s and peak travel from 9 to 18 counts. The +5
degree trial safely aborted at 1.118 rad/s after 19 counts, with no runtime
fault, so -5 degrees and randomized blocks were not attempted. Across the
ladder, raw pendulum ADC stayed within 3857--4035 and recorded no adjacent jump
greater than 1000 counts. Nevertheless, nonlinear pendulum validity was lost
without recovery in otherwise successful -2.5, +3, and -4 degree trials (571,
409, and 614 invalid samples respectively). This failure occurred without an
electrical dead-zone jump: innovation gating/reacquisition is now the blocker.
The qualified excitation envelope is +/-4 degrees, and randomized repeats wait
for estimator recovery improvements rather than collecting knowingly invalid
state trajectories.

On Blue, generate the reviewed plan without motor authority by omitting
`--execute`; add it only for an attended run after both executables are built:

```sh
PYTHONPATH=python python3 -m pidpendulum.coupled_excitation_sweep \
  --executable build/hardware/beaglebone_blue/runtime/pidpendulum_supervised_motor_excursion_runtime \
  --sensor-executable build/hardware/beaglebone_blue/runtime/pidpendulum_supervised_sensor_runtime \
  --runtime-config config/runtime/blue_dry_run.yaml \
  --output results/coupled-excitation-RUN_ID \
  --execute
```

Offline diagnosis localized the no-recovery defect to the endpoint guard, not
the continuity test. Reacquisition excluded the outer 256 ADC counts, while the
measured stable downward track occupies approximately 3900--4035. Consequently,
every sample after prediction expiry was discarded before the six-sample
continuity sequence could form. Reducing the guard to the empirically supported
32-count electrical endpoint region restored all three failed qualification
logs within 6--12 samples and left all three successful logs continuously
valid. Updated Python/native replay agreed within 6.1e-8 across all six logs.
Compound recipe IDs advance from v1 to v2 for this estimator change; replay
retains the historical 256-count guard for v1 evidence and uses 32 for v2.

Attended v2 hardware verification then completed the -2.5 and +3 degree
profiles without a fault, abort, dropped record, invalid pendulum sample, or
large ADC jump. Both returned exactly to their initial encoder count, and
Python replay matched the native state to within 9.6e-9. A subsequent -4 degree
attempt was stopped by the existing arm-speed guard at 1.105 rad/s before the
trajectory completed; motor output was disabled immediately, with no runtime
fault or dropped record and with the pendulum estimate still valid. Do not
interpret that bounded speed abort as an estimator-reacquisition failure or as
a completed -4 degree qualification.

Compound profiles advance to v3 after the -4 degree v2 run demonstrated that
the original 1 rad/s arm-speed guard could interrupt otherwise bounded motion.
V3 raises only that diagnostic guard to 5 rad/s; target angles, duty authority,
duty slew, settling admission, and estimator configuration remain unchanged.
This is still deliberately below the 10--15 rad/s envelope anticipated for
swing-up commissioning, while allowing the small-excursion controller to run
without treating ordinary arm acceleration as an overspeed event.

The attended -4 degree v3 hardware qualification completed without fault or
abort at a peak measured arm rate of 1.240 rad/s and peak pendulum rate of
3.489 rad/s. It reached 20% duty, displaced the arm by 18 encoder counts, and
returned exactly to its initial count. Pendulum ADC covered 3896--4022 without
a large adjacent jump. Most importantly, the pendulum estimate was invalid for
exactly six samples (30 ms), reacquired once, and remained valid thereafter.
Python replay matched the native state within 2.6e-8. This is direct live
hardware evidence that the 32-count endpoint guard permits bounded
reacquisition after the prediction window expires.

Subsequent characterization logs expose the estimator decision itself rather
than requiring it to be inferred from state-validity transitions. Each 200 Hz
record includes the latest wrapped pendulum innovation and gate, consecutive
rejection count, prediction-valid flag, reacquisition progress, and cumulative
completed-reacquisition count. Offline replay checks these diagnostics against
the Python estimator whenever the fields are present while retaining support
for older evidence. These signals distinguish ordinary innovation rejection,
expired prediction, and active reacquisition from a physical ADC dead-zone
crossing.

The first diagnostic -4 degree repeat completed but its log became a zero-byte
file after the board rebooted before Linux committed delayed filesystem writes.
The logger now calls `fsync` after its final flush and before reporting success.
A second repeat produced a durable 711-record log and completed with no fault,
abort, invalid pendulum sample, or dropped record. It contained 28 individual
innovation rejections, but no more than 11 consecutively, so prediction never
expired and reacquisition was not required. The largest innovation-to-gate
ratio was 3.00 (0.0899 rad versus the 0.03 rad minimum gate at ADC count 3961).
Together with the earlier six-sample recovery, this shows that ordinary dynamic
model/sensor disagreement can reject corrections without a dead-zone crossing;
state validity is withdrawn only after the configured 20 consecutive rejects.

Later full-authority hybrid traces exposed a rate dependence that the fixed
minimum gate could not represent. Across five powered logs (2,933 usable
samples), the smallest replay-qualified envelope was 0.15 rad plus 0.015 s
times absolute predicted pendulum rate, capped at 0.40 rad. It produced no
invalid sample and at most four consecutive rejections. Observed electrical-gap
artifacts reached 2.23 rad and therefore remain well outside the cap. The same
formula and constants are parity-tested in the Python and native estimators.

The first detached-arm powered qualification is separately allowlisted as
`m1-arm-position-qualification-positive-v1`. It commands a fixed native 5
degree minimum-jerk excursion over 1.5 seconds, returns over 1.5 seconds, and
holds the captured starting position for 1 second. Native limits cap duty at
5%, duty slew at 0.25/s, arm speed at 1 rad/s, and tracking error at 10 degrees.
The recipe cannot change those controller constants from YAML. With the battery
disconnected, the Blue build passed admission and correctly rejected START at
0 V while retaining STANDBY, a stationary encoder, and zero faults.

The first powered attempt completed without faults but produced no encoder
motion: feedback peaked at 1.42% duty, below the fitted detached-arm breakaway
range. The retained zero-motion log motivated fixed 4% directional static-
friction feedforward outside a 0.333-degree quiet band. Final duty remains
independently clamped at 5%, so compensation could not expand recipe authority
or chatter at the returned position. A second powered run reached that 5% cap
without encoder motion. The next reviewed step raises only the duty cap to
7.5% and feedforward to 6%; trajectory, slew, speed, error, and timing bounds
remain unchanged.

The 7.5% run produced the first repeatable encoder transition at 6.73% applied
duty but moved only one count (0.333 degrees). It completed with zero faults
and zero dropped records; battery samples spanned 7.53--8.40 V. This directly
measured static breakaway supersedes the earlier 3.8% model extrapolation for
the present mechanism state. The next step raises the cap to 10% and fixed
feedforward to 8%, while retaining every non-duty bound.

The 10% run also completed with zero faults but no encoder motion, showing the
single count observed at 7.5% was not a repeatable breakaway event. The next
qualification uses the already characterized 12.5% system-identification level
with 10.5% feedforward; it does not extrapolate beyond previously exercised
detached-arm duty.

The 12.5% qualification moved 28 encoder counts (9.33 degrees) and reached
1.08 rad/s. It aborted during the return when the measured speed crossed the
1 rad/s limit; no runtime fault occurred. This demonstrates that continuous
breakaway feedforward is too aggressive after motion begins and that the
original broad sweep does not resolve the intermittent low-duty transition.

The follow-up `detached-arm-breakaway-v1` experiment therefore uses open-loop
pulses at 8%, 9%, 10%, 11%, 12%, 13%, and 15% duty in both directions.
Three deterministically randomized, sign-paired blocks produce 42 trials. Each
pulse is followed by at least 5 s of settling, each block by at least 10 s, and
the runner requires a stationary two-count/0.05 rad/s window before continuing.
Native admission independently allowlists every sign and magnitude, limits arm
speed to 4 rad/s, validates 6.5--8.5 V battery voltage, and returns M1 to
STANDBY after every pulse. The data will estimate direction-specific breakaway
probability, motion delay, initial acceleration, coast-down, and battery-voltage
dependence without conflating those effects with a position controller.

The first attempt completed both directions through 11%. The 8--10% trials
produced at most one encoder count. Positive 11% moved 28 counts and peaked at
0.967 rad/s, whereas negative 11% produced only count-scale motion. Positive
12% then crossed the 1 rad/s abort at 215 ms, stopping the run as designed.
The maintained profile retains 400 ms through 11% but limits 12%, 13%, and 15%
to 150, 125, and 100 ms respectively. This preserves the observed early
acceleration window while keeping the higher-duty energy exposure bounded.

A second attempt showed that negative 11% could also cross 1 rad/s, depending
on the starting rotor/mechanism position. Because 1 rad/s was rejecting normal
breakaway rather than an anomalous response, the focused profile now uses a
4 rad/s abort. This remains below the 5.773 rad/s already observed during the
completed detached-arm broad sweep; duty and pulse-duration bounds are
unchanged.

The completed 4 rad/s run executed all 42 pulses with zero aborts, faults, or
dropped log records. For analysis, breakaway means reaching at least two
encoder counts (0.667 degrees) from the pulse-start count; single-count changes
remain below that declaration threshold. Mean displacement below is the
largest absolute departure from the start, including coast-down.

| Duty | Direction | Breakaway trials | Mean onset | Mean displacement | Peak speed |
| ---: | :---: | ---: | ---: | ---: | ---: |
| 8% | - | 0/3 | -- | 0.0 counts | 0.000 rad/s |
| 8% | + | 0/3 | -- | 1.0 counts | 0.259 rad/s |
| 9% | - | 0/3 | -- | 0.3 counts | 0.259 rad/s |
| 9% | + | 0/3 | -- | 1.0 counts | 0.259 rad/s |
| 10% | - | 0/3 | -- | 0.3 counts | 0.259 rad/s |
| 10% | + | 1/3 | 40.0 ms | 1.3 counts | 0.380 rad/s |
| 11% | - | 2/3 | 45.0 ms | 16.0 counts | 1.138 rad/s |
| 11% | + | 2/3 | 45.0 ms | 13.0 counts | 1.192 rad/s |
| 12% | - | 2/3 | 50.0 ms | 6.7 counts | 0.764 rad/s |
| 12% | + | 3/3 | 43.3 ms | 10.3 counts | 0.743 rad/s |
| 13% | - | 3/3 | 48.3 ms | 8.7 counts | 0.774 rad/s |
| 13% | + | 3/3 | 45.0 ms | 10.3 counts | 0.769 rad/s |
| 15% | - | 3/3 | 36.7 ms | 10.3 counts | 0.924 rad/s |
| 15% | + | 3/3 | 33.3 ms | 10.3 counts | 0.812 rad/s |

Battery samples during DRIVE spanned 7.249--8.323 V. Reliable breakaway for
this mechanism state requires about +12% or -13%; 11% is intermittent in both
directions, demonstrating a rotor/mechanism-position effect that cannot be
represented by one fixed directional threshold. The previously fitted
directional Coulomb terms describe motion after breakaway and are therefore
not replaced by these static-friction observations. Controller feedforward
should use a bounded breakaway boost that decays after encoder motion begins,
rather than applying the breakaway duty continuously.

The native arm-position controller now implements that policy directly. A new
directional request captures the encoder position and enables the configured
boost; two counts (0.667 degrees) of measured travel disable it. Entering the
quiet error band clears the direction state, and a later request or reversal
can arm one new boost. Ordinary PD feedback remains active throughout, while
duty magnitude and slew continue to be independently limited.

The detached-pendulum `m1-arm-position-motion-boost-v1` qualification retains
the earlier 5-degree, 1.5-second out-and-back trajectory. Its exact native
allowlist permits +12%/-13% starting boosts within a 15% duty cap, 1 duty/s
slew, and 2 rad/s speed abort. It must pass powered detached-pendulum return and
hold tests before this behavior is promoted to the attached free-decay run.
The established simulation profile still uses zero breakaway boost because the
current plant model has moving Coulomb friction but no static stick/release
state; applying hardware compensation to that incomplete model would create
false overshoot. Static friction will be added as a separately validated model
feature rather than silently retuning the existing dynamic fit.

The first powered detached-pendulum motion-boost qualification completed the
full 5-degree outbound, return, and hold sequence with zero faults, aborts, or
dropped records. Full-rate evidence showed 13.70% peak applied duty, 0.724
rad/s peak arm speed, and arm travel from -0.667 to +5.333 degrees relative to
the captured start. Battery samples spanned 7.385--7.844 V. The final arm count
exactly matched the captured reference. This qualifies the boost behavior for
the next low-amplitude attached-pendulum position/hold trial; it does not yet
authorize the longer repeated free-decay sequence.

The first attached-pendulum trial completed without faults, aborts, or dropped
records, but static friction stopped the arm near 3 degrees while the target
continued toward 5 degrees. Full-rate evidence recorded 13.54% peak duty,
0.801 rad/s peak speed, -0.333 to +3.000 degree arm travel, and pendulum ADC
counts from 3876 to 3950. The arm returned within one count of its reference.
This revealed that a single boost per direction is insufficient: the mechanism
can stick again before completing a slow trajectory.

The controller now re-arms the same-direction boost only when tracking error
remains outside the quiet band and measured arm speed stays at or below 0.05
rad/s for 100 ms. Any renewed two-count travel releases it again. Unit tests
cover release during motion, absence of premature re-arm, timed stall re-arm,
quiet-band reset, and direction reversal. The duty, slew, speed, error, and
trajectory bounds are unchanged for the repeat attached qualification.

The repeat attached trial reached 3.33 degrees, returned exactly to its
captured arm count, and completed with zero faults or aborts. Peak sampled duty
was 13.0%, peak sampled speed was 0.421 rad/s, and the pendulum ADC traversed
3907--3949 counts. Although static loading still prevented the full 5-degree
reference, the motion produced a measurable low-amplitude pendulum response
and demonstrated stable return/hold control.

The separately allowlisted `m1-attached-free-decay-capture-v1` recipe retains
that qualified excitation and extends the stationary arm hold to a 35-second
total armed interval. START additionally requires a valid pendulum ADC sample
between 3900 and 3975 counts, placing the pendulum in its calibrated down arc.
The native runtime continues logging arm state, raw ADC, duty, and battery at
200 Hz while holding the captured arm reference; the same lease, 15% duty,
1 duty/s slew, 2 rad/s speed, battery, and STANDBY bounds remain in force. This
first capture is a single low-amplitude evidence run, not authorization for the
eventual repeated/amplitude-varied campaign.

The first 35-second capture completed with 8,308 telemetry records, zero
dropped records, zero faults, and exact arm-count hold after return. Raw ADC
counts spanned 3823--3965 over the complete excitation and 3902--3961 during
the initial hold/decay window. A five-sample median filter followed by a robust
damped-sinusoid fit over elapsed time 3.01--4.50 s gave

`count(t) = c0 + exp(-lambda*t) * (A*cos(2*pi*f_d*t) + B*sin(2*pi*f_d*t))`

with damped frequency 1.531 Hz, decay rate 1.116 1/s, and 1.56-count RMS
residual. The corresponding damped period is 0.653 s; the inferred undamped
small-angle period is 0.649 s and damping ratio is approximately 0.115. The
cardinal calibration's fitted slope is -675.45 counts/rad, making the fitted
initial oscillation amplitude about 3.04 degrees. The implied pendulum pivot
inertia from measured mass and COM is 0.001047 kg m^2, within 1.2% of the
existing 0.00106 kg m^2 estimate derived from video.

The exponential damping value is only an equivalent small-amplitude result:
the envelope collapses to count-scale motion after roughly two cycles, which
is consistent with substantial Coulomb/static pivot friction. It must not yet
replace the existing viscous coefficient. Repeated captures at several larger
initial amplitudes are required to separate amplitude-independent loss per
cycle from velocity-proportional damping and to quantify trial variation.

The next tier is separately allowlisted as
`m1-attached-free-decay-medium-v1`. It changes only the native arm reference
from 5 to 10 degrees; the 1.5-second outbound/return timing, 35-second capture,
15% duty, 1 duty/s slew, 2 rad/s speed abort, down-angle START gate, battery
bounds, and STANDBY termination are unchanged. Promotion to a still larger
tier depends on clean completion and a measurably larger pendulum decay rather
than assuming arm-reference angle maps directly to pendulum amplitude.

The medium capture returned and held the exact arm count and retained 31.65 s
of decay data, but a 1.43 V battery sample latched the voltage fault 0.35 s
before scheduled completion. No log records were dropped. The valid window's
robust fit produced only 2.88 degrees initial pendulum amplitude, versus 3.04
degrees for the low tier, despite the arm reaching approximately 10.3 degrees.
Its fitted damped period was 0.660 s and equivalent damping ratio was 0.150.
Thus larger arm travel does not reliably establish a chosen pendulum release
angle, and this tier is not promoted further.

The next method holds the arm fixed and uses a measured manual pendulum release.
`m1-manual-free-decay-10deg-v1` accepts START only with ADC count 3780--3850,
centered on the approximately +10-degree count of 3815 derived from the fitted
-675.45 count/rad slope. Native arm excursion is exactly zero; position hold,
35-second logging, duty/slew/speed/battery bounds, and terminal STANDBY remain
unchanged. The release cue establishes the experiment epoch, and subsequent
5- and 20-degree recipes will be added only after this method is validated.

The first accepted manual 10-degree release completed all 35.005 s with zero
faults, aborts, or dropped records. The fitted initial amplitude was 10.21
degrees, validating the ADC-based placement method. A robust exponential-sine
fit from 0.515--4.50 s produced 1.603 Hz damped frequency, 0.624 s damped
period, 1.057 1/s decay rate, and 0.104 equivalent damping ratio, but residual
error increased to 6.81 counts. The arm moved from -7 to +4 encoder counts
relative to its captured reference (3.67 degrees peak-to-peak) as it reacted to
pendulum torque. That base motion is large enough to bias both frequency and
damping; the apparent shorter period at larger amplitude is contrary to the
isolated simple-pendulum trend and confirms the fit is coupled, not a clean
free-pendulum estimate.

The manual placement/release method is therefore validated, but additional
amplitude tiers are paused until the arm boundary is improved. Preferred
measurement is a mechanically locked arm with motor disabled. If a rigid lock
is impractical, a separately qualified stiffer active-hold controller must
limit reaction to at most one encoder count, and analysis must retain measured
arm motion as an input rather than treating the pivot as inertial ground.

A passive retry used a physical arm restraint, battery disconnected, motor
never armed, and the same 200 Hz native sensor logger. The arm encoder remained
exactly constant for all 5,213 telemetry records, validating the restraint.
The recorded release fit to 6.42 degrees initial amplitude, 1.548 Hz damped
frequency, 0.646 s damped period, 0.538 1/s decay rate, and 0.055 equivalent
damping ratio with 3.87-count RMS residual. The inferred undamped period was
0.645 s. This agrees closely with the original video-derived 0.652 s period and
removes the active-hold trial's nonphysical amplitude trend. Physical arm
restraint with passive logging is therefore the preferred pendulum free-decay
method; repetitions and larger measured releases remain necessary for a
Coulomb-plus-viscous friction fit.

The restrained repeat also held the arm at one exact encoder count for all
5,450 records. Its fitted initial amplitude was 5.74 degrees, damped period
0.64595 s, decay rate 0.672 1/s, equivalent damping ratio 0.069, and fit
residual 4.21 counts. The two restrained periods differ by only 0.00024 s
(0.04%), demonstrating excellent frequency repeatability. The smaller release
showed the larger equivalent damping ratio, the expected signature when a
roughly amplitude-independent Coulomb loss contributes alongside viscous loss.
A restrained release near 15 degrees is the next useful point for separating
those terms.

The larger restrained release fit to 14.69 degrees initial amplitude, 1.547 Hz
damped frequency, 0.64659 s period, 0.146 1/s decay rate, 0.015 equivalent
damping ratio, and 3.42-count RMS residual. The arm encoder again remained
exactly constant. Across all three restrained traces, detected turning-point
amplitude decreased by 0.518 +/- 0.188 degrees per half-cycle (median 0.500
degrees), or about 1.04 degrees per full cycle. A constrained nonnegative
viscous-plus-constant-loss fit places essentially all presently resolved loss
in the constant term. Using small-angle stiffness `m*g*l` and half-cycle work
gives an estimated pivot Coulomb torque of approximately 0.00044 N m.

This is the first direct friction estimate suitable for a Coulomb/stiction
pendulum-pivot model. The existing 0.00017 N m s viscous coefficient was fitted
before a Coulomb term existed and should be treated as an equivalent placeholder,
not added unchanged to the new dry-friction estimate. Simulator changes require
a separate model version and validation against all three retained traces.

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

### 10.1 First bounded powered hybrid attempt

The first powered swing-up attempt used the versioned
`config/hybrid/hybrid_first_powered.yaml` envelope: 20% maximum swing-up duty,
40% maximum balance duty, a 27 rad/s estimated-pendulum-rate guard, and a
9-second armed deadline. The operator observed brief arm and pendulum
oscillation before the runtime safely returned to STANDBY. The captured run
ended after 195 samples (0.97 s), reached 20% duty, moved the arm 0.343 rad
(19.6 degrees), reached 2.24 rad/s arm rate and 8.61 rad/s estimated pendulum
rate, and observed a 7.68--8.47 V battery range.

The shutdown was `sensor_invalid`, not an overspeed or deadline event. During
an ADC-track-gap reversal, the cyclic decoder selected an equivalent pendulum
angle branch separated from the prediction by one revolution. The estimator
had compared those continuous representations directly, creating a false
approximately 2-pi innovation and eventually reaching the 20-rejection
invalidity threshold. Both native and Python estimators now gate pendulum
innovation with the shortest wrapped angular error while retaining a
continuous corrected state. Exact native replay of the captured samples after
the correction reports zero invalid samples, one ordinary wrap, no
reacquisition, and a valid final prediction. An empirical adjacent-branch unit
test prevents regression.

This result qualifies the diagnosis and software correction; it does not yet
qualify swing-up or capture. Repeat the same authority envelope before raising
duty, duration, or speed limits, and analyze its JSONL record before changing
the profile.

The repeat retained that envelope and ran for 216 armed samples (1.11 s), with
0.569 rad arm travel, 2.24 rad/s peak arm rate, 11.72 rad/s peak estimated
pendulum rate, and a 7.67--8.66 V battery range. It exposed the remaining
qualification gap: inconsistent codes in the 256-count endpoint bands still
consumed the ordinary consecutive-innovation-rejection budget. Codes 0--41
during the physical gap therefore produced a second `sensor_invalid` stop.

Endpoint codes can represent either real near-endpoint motion or the floating
wiper. The refined estimator accepts them when consistent, preserving the
previously qualified reversal recovery, but treats an inconsistent endpoint
code as electrically ambiguous: it is rejected as a correction without
advancing the consecutive central-track rejection counter. Replaying the 216
powered samples with this rule yields zero invalid samples, one completed wrap,
and at most one consecutive central-track rejection. Contradictory codes on
the central track still invalidate after the existing 20-sample bound.

The first automated-runner repeat then armed for 108 samples (0.54 s), reached
20% duty, moved the arm 0.257 rad, and observed 5.43 rad/s peak estimated
pendulum rate. The endpoint policy worked, but the physical pendulum departed
the high rail more slowly than open-loop prediction. Once count 3830 entered
the central track, the approximately 0.48 rad disagreement correctly consumed
the 20-sample central-track budget and stopped the run.

The estimator now permits proactive endpoint reanchoring only after six
coherent samples move at least 32 ADC counts toward the track, remain within
the existing step/rate bounds, and stay within 0.5 rad of prediction. It resets
pendulum position/rate covariance from that measured motion before ordinary
central-track gating resumes. Stationary rail noise and random gap codes cannot
meet the directed-excursion condition. Exact replay of all 108 powered samples
performs one reanchor, remains valid, and reduces the maximum central-track
rejection burst from 20 to one.

The same 20% envelope then completed its full nine-second armed deadline with
1,800 samples, zero faults, zero skipped releases, three endpoint reanchors,
and a maximum five-sample rejection burst. Peak arm and estimated pendulum
rates were 5.27 and 19.54 rad/s; battery telemetry covered 7.18--8.73 V. The
controller remained in SWING_UP throughout. Pendulum motion reached about
plus/minus 1.53 rad (plus/minus 88 degrees) from hanging down, never entered
CAPTURE, and therefore did not exercise BALANCE. This physically validates the
reanchor behavior and complete bounded lifecycle, but contradicts the nominal
simulation's predicted 20% capture. Analyze energy-transfer/model mismatch
before changing the hardware authority envelope.

#### 10.1.1 Physical-versus-simulated energy-transfer fit

Turning-point comparison on the complete nine-second trace shows the hardware
reaching 0.72 rad at 1.10 s, 1.07 rad at 2.89 s, 1.39 rad at 4.88 s, and a
plateau near 1.53 rad after 6.6 s. The nominal simulation reaches 1.20 rad by
1.07 s, 1.89 rad by 2.83 s, and 2.51 rad by 5.45 s before capture. Bus voltage
cannot explain the shortfall: hardware measured mostly above the simulation's
fixed 7.4 V assumption.

A read-only sensitivity fit using 8.0 V and the existing robustness
`motor_torque_scale` places the best tested amplitude-growth match near 0.35,
with 0.076 rad turning-amplitude RMSE. That case predicts 19.67 rad/s peak
pendulum rate versus 19.54 rad/s measured, but 6.43 rad/s peak arm rate versus
5.27 rad/s measured. The result is consistent with the model's explicitly
unmodeled gearbox efficiency/loss, but one closed-loop trace cannot separate
effective torque, arm loss, backlash, and state-estimation error. Therefore
0.35 is a provisional controller-design sensitivity, not a promoted motor or
plant parameter.

A stricter logged-input replay used the exact 200 Hz duty sequence, measured
battery voltage, measured initial estimate, and a 70/30 chronological
train/holdout split. A deterministic coarse grid over effective torque and both
friction scales selected 0.30 torque, 1.5 arm-friction, and 1.5
pendulum-friction scales. Full-resolution 0.25 ms validation remained poor:
training RMSE was 0.177 rad arm/0.790 rad pendulum, while the then-held-out
validation RMSE
grew to 0.347/1.087 rad. Final simulated pendulum displacement was 0.145 rad
versus 1.278 rad measured. Therefore the 0.35 turning-envelope match is not a
predictive time-domain model; phase, backlash/compliance, torque asymmetry, or
state-estimate-versus-truth effects remain material.

With that sensitivity, the current 0.4 energy gain does not capture at 20--50%
duty caps; caps above about 40% are inactive because the energy law requests
less. A 0.6 gain creates capture attempts around 6--7 s but the tested cases
subsequently enter FAULT or lose capture near the current rate envelope.
Higher gains are non-monotonic. Do not infer a safe next hardware duty merely
by dividing 20% by the fitted scale. Retune energy shaping, capture, and safety
together against the provisional efficiency range first.

#### 10.1.2 Direction-paired passive capture identification

Four one-condition hardware runs captured five seconds of true bridge-COAST
motion at a demonstrated reachable energy scale of 1.04: one development and
one then-held-out validation run in each pendulum direction. All four acquired within
3.63 seconds, completed their coast interval, and reported no controller fault
or skipped control deadline. The two isolated low battery readings occurred on
the final shutdown sample after coast completion; the powered trajectory data
remained above 7.08 V.

The maintained model's 100 ms holdout RMSE was 0.04363 rad arm position,
0.14758 rad pendulum position, 0.48560 rad/s arm rate, and 1.07355 rad/s
pendulum rate. A direction-separated seven-parameter fit improved all holdout
signals, but positive and negative coast-decay terms saturated opposite 4x
bounds. Those loss terms are not identifiable from this data and are rejected.

The shared inertia estimates were stable across direction splits: 2.27 times
the maintained effective arm inertia and 1.04 times the pendulum pivot inertia.
Applying only those two corrections improved every validation signal,
including pendulum-rate RMSE to 0.90415 rad/s. The experimental
`capture_coast_inertia_candidate_v1.yaml` records this simulation-only
candidate. It does not replace `restrained_decay_v1.yaml`, alter deployed LQR
gains, or justify MPC yet. Validate it at additional release energies before
promotion.

The denser short-horizon validator, using 0.1-second window spacing across the
same validation pair, independently confirmed improvement through the
MPC-relevant 50--300 ms range. At 100 ms, arm position improved from 0.04265 to
0.03164 rad, pendulum position from 0.13610 to 0.13300 rad, arm rate from
0.46082 to 0.35260 rad/s, and pendulum rate from 1.25057 to 1.19493 rad/s. At
500 ms, pendulum errors became slightly worse even while arm position improved,
so this candidate is a short-horizon correction rather than a globally
validated plant.

A second direction-paired experiment at energy scale 1.10 then tested the
candidate outside its 1.04 fitting and holdout data. Both directions acquired
within 4.01 seconds and completed five seconds of passive coast with no fault
or skipped deadline. Across 249 independent 100 ms coast windows, the inertia
candidate improved arm-position RMSE from 0.04086 to 0.02695 rad, pendulum
position from 0.06529 to 0.05613 rad, arm rate from 0.43743 to 0.29841 rad/s,
and pendulum rate from 0.75826 to 0.63307 rad/s. Improvements persisted at 200
and 300 ms. At 500 ms, pendulum-position and rate errors worsened substantially
to 0.29877 rad and 3.28411 rad/s. This independently validates the shared
inertia correction for a short-horizon capture optimizer but rejects using the
candidate as an open-loop long-horizon plant.

The candidate inertias were then used to regenerate a separate simulation-only
LQR/observer design. Its gain in canonical state order is
`[-6.46817, 64.09189, -3.72655, 5.30410]` V/state-unit; closed-loop and observer
spectral radii are 0.98764 and 0.94118. Exact ±15-degree initializations abort,
so this first design is not a drop-in replacement for the existing controller.
At ±12 and ±5 degrees, inside the existing 15-degree handoff gate, 55 of 64
observer robustness cases pass. The failures are high damping at ±12, weak
drive/low bus at ±12, two-tick observation delay at ±12, the negative
capture-rate disturbance at −12, and combined adversity at ±12. The candidate
therefore supports further capture-envelope design in simulation but remains
excluded from Blue deployment.

A direction-symmetric handoff grid then exercised the candidate observer/LQR
at 3, 6, 9, and 12 degrees, with pendulum motion toward upright, arm rates of
−2/0/+2 rad/s, and pendulum rates permitted by the 60 ms lead-time rule. Only
40 of 60 broad-boundary cases passed. Repeating around the physically observed
arm-rate neighborhood of −1/0/+1 rad/s produced 68 passes in 72 cases. The four
failures all used 2 rad/s pendulum approach with adversely signed 1 rad/s arm
motion at 9 or 12 degrees. Every tested case inside 12 degrees, 1.5 rad/s
pendulum rate, and 1 rad/s arm rate passed in both directions. The
`hybrid_capture_coast_inertia_candidate_v1.yaml` simulation profile records
that conservative box; deployed handoff limits remain unchanged.

The complete downward-start hybrid simulation with this conservative box first
entered passive capture at 8.19 s and BALANCE at 13.93 s. Extending the
simulation-only observation window from 15 to 20 seconds produced 6.07 seconds
of sustained BALANCE, no abort, 0.00358 rad final upright error, 0.40 peak duty,
0.744 A peak modeled current, 6.01 rad/s peak arm rate, and 23.67 rad/s peak
pendulum rate. The run satisfies the existing hybrid acceptance criteria. This
shows the tighter box is reachable in the candidate model; it does not yet
qualify the candidate gain or limits for Blue.

The complete 20-second hybrid uncertainty matrix accepted only 4 of 17 cases:
nominal, low pendulum mass, wider measured dead zone, and two-tick sensor
dropout. A read-only 30-second extension separated late capture from genuine
failure and increased acceptance only to 6 of 17 by adding low damping and
four-count sensor noise. Four plant variants never reached BALANCE; seven
variants entered BALANCE and later faulted, including inertia/mass changes,
weak drive, observation delay, release disturbance, and combined adversity.

Tightening admission further to 8 degrees, 1.0 rad/s pendulum rate, and 0.75
rad/s arm rate did not solve the problem. It reduced faults by withholding
handoff, but accepted only 5 of 17 cases in 30 seconds; several trajectories
remained indefinitely in CAPTURE or returned to SWING_UP. This rejects further
static-box tightening as the next strategy. The evidence supports a predictive
capture action that deliberately moves the arm and shapes the terminal state,
using the newly validated 100--300 ms model horizon, before handing authority
to LQR.

#### 10.1.3 Predictive-capture feasibility slice

The first simulation-only predictive-capture prototype exhaustively scored
two-stage duty sequences over 200 ms. Although it reduced modeled terminal cost
for all six measured 1.04/1.10 coast-entry states, one decision required about
350 ms on the development Mac, 70 times the 5 ms control deadline. It was
rejected before hybrid integration.

A reduced receding-horizon search evaluates five constant duties with one RK4
step per control interval. It runs in about 7.0 ms in Python. Adding only a
hold-or-midpoint-reversal sequence library runs in about 5.65 ms median; a
fixed-size C++ port could plausibly meet the Blue deadline. Both variants honor
the existing 20 duty/s first-move slew limit and retain the 20% capture-action
bound.

Closed-loop candidate-model rollout from the six measured entry states reached
the conservative LQR box in only four cases. A 300 ms constant-action horizon
reached three. Four-times-stronger rate costs reached only one and were
rejected. Scanning 0--2.5 seconds of later measured coast states recovered only
one additional state from one failed trace and none from the other. Therefore
the prototype remains disconnected from `SwingUpBalanceController`; lowering
its computational cost alone does not establish a useful capture policy. The
next slice needs a structured arm-position/return trajectory or offline
trajectory optimization capable of handling multiple pendulum rotations,
rather than further scalar cost-weight tuning.

The offline direct-shooting tool
`python/pidpendulum/capture_trajectory_optimization.py` implements that next
slice. It globally searches fifteen 100 ms duty targets, simulates the existing
20 duty/s slew and 20% capture authority at 5 ms, and minimizes the worst
normalized state across a three-release dwell window anywhere in the 1.5 s
trajectory. Fixed-terminal-time objectives were explicitly rejected: they
failed both difficult measured entries even with a global search, while the
reach-set objective correctly recognizes a usable crossing whenever it occurs.

With deterministic seed 4087, dwell-aware optimization reaches the conservative
12-degree/1.5 rad/s/1 rad/s LQR box for all six measured 1.04 and 1.10 entry
states. Handoff times range from 0.155 to 1.29 s. Five solutions finish within
0.10 degrees of upright with near-zero rates; the early solution enters at 1.75
degrees, −1.15 rad/s pendulum rate, and 0.47 rad/s arm rate. Four solvers exhaust
their generation budget but still meet the physical reach criterion; numerical
optimizer convergence is therefore reported separately from capture success.
The generated sequences remain offline design data and are not replayable Blue
commands. The next slice must extract feedback structure and test sensitivity
to initial-state and model errors.

A five-neighbor state-local policy fitted from only the first four 1.04 expert
trajectories succeeds on all four development entries and both untouched 1.10
entries. It uses 1,200 normalized state/duty samples, reaches the handoff set in
0.115--1.175 s, and requires about 22.5 microseconds per Python lookup. A global
quadratic ridge policy was rejected despite modest duty RMSE because it reached
only one of six cases. Full-resolution nearest-neighbor data are required:
temporal downsampling to 600/300/240/120 samples reduced success to 5/4/4/3 of
six respectively.

One-at-a-time perturbations expose that nominal success is not yet robust. The
four-trajectory policy passes 49 of 78 cases spanning +/-2 degrees, +/-0.25
rad/s arm rate, +/-0.5 rad/s pendulum rate, +/-10% battery, and +/-10% arm and
pendulum inertia. It passes zero of six +10% pendulum-inertia cases and two of
six -10% cases. Adding all six nominal trajectories reduces performance to
45/78 and is rejected.

Four additional expert trajectories were optimized for +/-10% pendulum inertia
in both directions. Although every expert reaches the dwell-qualified set, a
library fitted with those examples fails both untouched 1.10 entries. The same
instantaneous measured state now has conflicting expert actions for different
unobserved inertia assumptions, so a memoryless state-only policy cannot
identify which label applies. Indiscriminate expert-library expansion is
therefore rejected. The next slice should optimize a common policy/trajectory
against the inertia ensemble, or add a separately qualified history-based
parameter estimate; robust ensemble optimization is preferred first.

The robust-ensemble follow-up minimizes the worst member cost for nominal and
+/-10% pendulum pivot inertia while requiring one common duty sequence. The
optimizer objective now gives hard capture-box violation priority over smooth
distance-to-upright cost; without that ordering, a near miss at 1.57--1.63
rad/s could incorrectly outrank a valid but less central release. Common
trajectories were found in both directions, and all six member rollouts reached
the unchanged 12-degree/1.5-rad/s/1-rad/s dwell-qualified box. This establishes
robust open-loop reachability for the tested uncertainty, not a feedback policy.

Two trajectory-library fits were then rejected. Appending the six ensemble
rollouts to the four nominal development experts reached 11 of 12 listed cases
but failed one untouched 1.10-energy holdout. Replacing the two corresponding
nominal experts produced the same holdout failure. Neighbor counts 1, 3, 5, 7,
and 9 did not recover it. Consequently, the 49-of-78 perturbation baseline has
not been superseded and no Blue integration is authorized. The next design
slice must add short state/action history for online hidden-plant inference or
run a bounded predictive optimizer online; further memoryless library expansion
is not supported by the evidence.

A first delay-embedding experiment tested whether the missing information could
be recovered cheaply. Its feature vector retained the current periodic state
and added earlier applied duty plus either the delayed state or the change in
both measured rates. Delays of 25, 50, 100, and 200 ms and neighbor counts 1,
3, and 5 were evaluated with both replacement and appended robust libraries.
No combination retained both untouched 1.10-energy holdouts. The best cases
recovered one direction while losing the other, reaching 9/10 or 11/12 listed
rollouts. Lookup remained approximately 42 microseconds in Python, so compute
was not the failure. This simple nearest-neighbor delay embedding is rejected;
the next feasibility slice should use an explicitly bounded online predictive
search whose candidate actions are evaluated against the plant ensemble.

The bounded online follow-up evaluates the fixed hold/midpoint-reversal action
library against nominal and +/-10% pendulum inertia at every simulated 5 ms
release. With the original smooth 200 ms terminal cost it reached four of six
measured entries, including both untouched 1.10-energy entries, but missed two
development cases. Median Python decision time was 16.8--18.0 ms and maxima
were 21.4--23.0 ms, so it also missed the Blue deadline before C++ porting.
Giving hard capture-box violation dominant terminal weight reduced recovery to
one of six: the short horizon cannot yet see the distant admissible set, so the
hard terminal objective supplies poor local guidance. Both variants remain
simulation-only. The next search must use a longer structured horizon with a
bounded beam or explicit terminal value approximation; merely porting this
action library would preserve its recovery failures.
