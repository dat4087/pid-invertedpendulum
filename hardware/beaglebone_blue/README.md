# BeagleBone Blue hardware runtime

This directory contains BeagleBone-specific process-boundary components. The
earlier LED vertical slice remains under `apps/control_loop_hello`.

`runtime/` currently provides:

- `PosixMonotonicClock`, which implements absolute `CLOCK_MONOTONIC` releases;
- `ProcessOwnerLock`, a nonblocking advisory lock preventing concurrent backend
  ownership;
- strict version-1 runtime-profile parsing, locked-memory/stack preparation,
  and fail-closed `SCHED_FIFO` setup;
- an allocation-free nonlinear C++ state estimator, parity-tested against the
  Python reference through ADC gaps, reversals, and changing motor actions;
- `pidpendulum_supervised_sensor_runtime`, which combines live E1/AI0 sampling,
  that estimator, the production scheduler/lease/IPC lifecycle, and canonical
  logging while structurally accepting only zero-duty STANDBY;
- the bounded `PDP/1` supervisor server and dependency-free systemd readiness,
  stopping, and service-watchdog notifications; and
- `pidpendulum_runtime_dry_run`, a bounded 200 Hz no-I/O daemon skeleton that
  exercises scheduling, externally renewed leases, runtime telemetry, signal
  cleanup, and safe shutdown without initializing `librobotcontrol`. Its
  compiled-in 5%/100 ms one-shot pulse exercises native pulse expiry and an
  arm-speed trip against inert state; no action reaches physical I/O.

The daemon accepts the bounded local `PDP/1` Unix-socket protocol from
`pidpendulum.blue_supervisor`. The IPC thread parses commands and reads telemetry
but never accesses hardware. The control thread consumes a fixed-capacity SPSC
command queue and publishes through a nonblocking triple buffer.

```text
PDP/1 CONFIGURE
PDP/1 START <generation>
PDP/1 RENEW <generation> <sequence>
PDP/1 STOP
PDP/1 RESET
PDP/1 STATUS
PDP/1 SHUTDOWN
```

Each connection carries one newline-terminated command and response. The socket
permits only same-user peers, is mode `0660`, rejects oversized lines, and times
out a partial client without delaying control. Successful queueing does not mean
a state transition completed; clients confirm transitions through `STATUS`.

This daemon still cannot authorize real hardware. `CONFIGURE` resets only the
compiled-in no-I/O bounded pulse; motor-capable configuration and hardware
adapters remain deferred. The reviewed profile is
`config/runtime/blue_dry_run.yaml`; the inert service template and its security
assumptions are documented under `deploy/systemd/`.

## Sensor-only native estimator qualification

`pidpendulum_estimator_sensor_runtime` reads E1 and AI0 at 200 Hz and runs the
deployable nonlinear estimator without constructing or initializing a motor
backend. It preallocates the complete run, performs no output during sampling,
and emits raw samples, estimated state, covariance, innovation decisions, and
release timing as JSON Lines afterward. A bell and stderr message identify the
start and completion of the bounded capture.

Build and run a 30-second manual-motion capture on Blue:

```sh
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Debug
CMAKE_BUILD_PARALLEL_LEVEL=1 cmake --build build \
  --target pidpendulum_estimator_sensor_runtime
build/hardware/beaglebone_blue/runtime/\
pidpendulum_estimator_sensor_runtime --seconds 30 \
  > estimator-sensor.jsonl
```

During the run, rotate the pendulum repeatedly through the ADC track gap and
include at least one reversal while it is in the gap. Move the arm in both
directions as well. The executable accepts only a duration from 1 to 120 seconds
and has no option capable of enabling motor output.

Copy the log to the Mac and verify ARM-native results against Python:

```sh
pixi run estimator-capture-replay estimator-sensor.jsonl
```

The replay requires identical validity, faults, sequence, innovation decisions,
and rejection counts. It applies reviewed cross-architecture numeric bounds of
0.0001 rad for position, 0.02 rad/s for velocity, and 0.01 for covariance.
These are ARM GCC/libm versus Apple Silicon tolerances; same-host native parity
continues to use the much tighter regression threshold.

The estimator clears pendulum validity after 20 consecutive innovation
rejections. Recovery requires six consistent samples outside a 256-count guard
at each ADC rail, with no adjacent decoded step above 0.15 rad. These are
provisional fail-closed/reacquisition settings pending free-motion validation.

## Supervised sensor runtime

Build and start the production-shaped, motor-disabled daemon on Blue:

```sh
CMAKE_BUILD_PARALLEL_LEVEL=1 cmake --build build \
  --target pidpendulum_supervised_sensor_runtime
build/hardware/beaglebone_blue/runtime/\
pidpendulum_supervised_sensor_runtime \
  --config config/runtime/blue_dry_run.yaml \
  --lock /tmp/pidpendulum-supervised-sensor.lock \
  --socket /tmp/pidpendulum-supervised-sensor.sock \
  --log supervised-sensor.jsonl
```

The executable contains no `rc_motor` symbol, constructs no motor object, uses
`DisabledController`, limits output to zero, and rejects any backend action
other than STANDBY. Use `pidpendulum.blue_supervisor` from a persistent Blue
process to configure, start, renew the short lease, stop, reset, and shut down.
Starting separate Python processes for each renewal is too slow for the reviewed
lease period and correctly produces `supervisor_expired`.

STATUS includes raw E1/AI0/battery values, full estimated validity, all four SI
state values, requested/applied bridge and duty, lease state, and scheduler
timing. Copy the completed log to the Mac and replay it with:

```sh
pixi run supervised-sensor-replay supervised-sensor.jsonl
```

The first complete lifecycle test exercised ordinary STOP, restart, lease
expiry, RESET, and SHUTDOWN. A final concise run logged 87 armed samples with
zero non-STANDBY intent and 2.45e-9 maximum Mac/Blue state difference.

The shared runtime profile also configures a 27 rad/s absolute estimated
pendulum-rate boundary. The allocation-free native safety supervisor checks it
after controller evaluation and before the limiter/backend. Reaching either
signed boundary substitutes STANDBY, records the distinct `limit_exceeded`
fault, and revokes authority until an explicit safe reset. This protection is
present in the sensor and motor-STANDBY compositions even though their
`DisabledController` and zero-authority limiter already prevent motor drive.

## Native hybrid sensor-shadow runtime

`pidpendulum_hybrid_sensor_shadow_runtime` runs the complete native energy
shaper, SWING_UP/CAPTURE/BALANCE supervisor, and observer/LQR against live
E1/AI0 estimator state without creating or linking a motor backend. Its final
`StandbyOutputLimiter` independently converts every controller request to
zero-duty STANDBY, and the sensor-only backend rejects any other applied action.
Requested duty and controller mode remain visible in STATUS and JSONL for
qualification of the exact deployable code path.

Build and start it on Blue:

```sh
CMAKE_BUILD_PARALLEL_LEVEL=1 cmake --build build \
  --target pidpendulum_hybrid_sensor_shadow_runtime
build/hardware/beaglebone_blue/runtime/\
pidpendulum_hybrid_sensor_shadow_runtime \
  --config config/runtime/blue_dry_run.yaml \
  --lock /tmp/pidpendulum-hybrid-shadow.lock \
  --socket /tmp/pidpendulum-hybrid-shadow.sock \
  --log hybrid-shadow.jsonl
```

Use the ordinary persistent `pidpendulum.blue_supervisor` client to CONFIGURE,
START, renew the lease, STOP, and SHUTDOWN. After copying the log to the Mac,
verify exact requested-action/mode replay and the applied-output invariant:

```sh
pixi run hybrid-shadow-replay hybrid-shadow.jsonl
```

The first ARM-native run contained 418 armed 200 Hz samples in one lease
segment. Mac replay found zero requested-action mismatches, zero mode
mismatches, exactly zero maximum duty error, and zero applied-authority
violations. Symbol inspection also confirmed the executable has no `rc_motor`
reference. This qualifies observation and intent only; it does not grant motor
authority or reproduce a simulated swing-up while the mechanism remains still.

## First bounded powered hybrid candidate

`pidpendulum_first_powered_hybrid_runtime` is a deliberately separate
motor-capable composition for the first physical hybrid trial. Its controller
profile is recorded in `config/hybrid/hybrid_first_powered.yaml`: 20% maximum
swing-up duty, 40% maximum balance duty, a 27 rad/s pendulum-rate guard, and a
9-second armed deadline. It is not a general-purpose run target and its limits
must not be raised based only on simulation.

The first run ended safely after 0.97 seconds with `sensor_invalid`. It reached
20% duty and produced brief arm/pendulum oscillation; it did not trip the speed
guard. Analysis found that the estimator had used direct subtraction for a
cyclic pendulum-angle innovation. An equivalent decoded branch across the ADC
gap then appeared to be almost one revolution away. The estimator now gates
the shortest wrapped angular difference, with matching native/Python behavior
and a regression test derived from the run. Offline replay of all 195 samples
is valid after that correction. A second run must retain the same envelope so
that it validates the correction independently of any authority change.

That repeat used the same envelope and reached 216 armed samples before another
safe `sensor_invalid` stop. The cyclic branch was correct, but inconsistent ADC
codes 0--41 inside the endpoint band consumed the general innovation-rejection
budget. The estimator now permits consistent endpoint corrections while
treating inconsistent endpoint codes as electrically ambiguous prediction-only
observations. Central-track contradictions still use the 20-sample invalidity
threshold. Replay of the repeat log after this refinement has zero invalid
samples, one wrap, and a maximum consecutive central-track rejection count of
one. This correction is regression-tested in both native and Python paths; it
does not authorize a higher powered envelope.

The first run through the automated lifecycle reached 108 armed samples before
a central-track `sensor_invalid` stop. This was not another floating-wiper
classification error: after reversing near the high rail, real motion was
about 0.48 rad behind open-loop prediction when the ADC returned to the central
track. A proactive endpoint reanchor now requires six coherent samples and at
least 32 counts of directed motion toward the track before resetting pendulum
position/rate. Exact replay performs one reanchor and keeps all captured
samples valid; random or stationary rail readings cannot satisfy admission.

The unchanged repeat with endpoint reanchoring completed the entire nine-second
deadline: 1,800 armed samples, zero faults, zero skipped releases, and three
controlled reanchors. It remained in SWING_UP and reached only about plus/minus
88 degrees from downward, so neither CAPTURE nor BALANCE was exercised. This
qualifies the bounded runtime and estimator at 20% authority, not successful
swing-up. Preserve the log and investigate physical-versus-simulated energy
transfer before raising authority.

### Reproducible remote lifecycle

Use the repository runner instead of composing supervisor commands manually.
The default command starts the native daemon, verifies CONFIGURE and DISARMED,
requests shutdown, retrieves the complete JSONL log, and never requests motor
authority:

```sh
pixi run remote-powered-hybrid
```

After the fixed profile has been reviewed and the mechanism is prepared, the
explicit form runs exactly one powered lifecycle:

```sh
pixi run remote-powered-hybrid --execute
```

The Mac wrapper sounds the system cue before SSH execution. The Blue-local
runner then provides an independent three-second countdown, starts generation
1, renews its lease locally every 40 ms, recognizes the exact
`ARMED_MANUAL` state, and requests STOP plus SHUTDOWN. The native executable
retains the 20%/40% authority limits, 27 rad/s rate boundary, and nine-second
armed deadline. Logs are copied to `build/first-powered/` with UTC timestamps.
If IPC fails, the runner first attempts STOP, waits beyond the lease period,
then requests shutdown before using process termination as a last resort.

## Supervised motor-STANDBY runtime

`pidpendulum_supervised_motor_standby_runtime` adds the real M1 backend beneath
the same supervised sensor/estimator pipeline while retaining
`DisabledController` and a zero-duty/zero-slew limiter. It initializes M1 with
the documented polarity, immediately forces channel COAST plus global STANDBY,
and rejects every non-STANDBY request through the unchanged controller, limiter,
and backend layers.

```sh
CMAKE_BUILD_PARALLEL_LEVEL=1 cmake --build build \
  --target pidpendulum_supervised_motor_standby_runtime
build/hardware/beaglebone_blue/runtime/\
pidpendulum_supervised_motor_standby_runtime \
  --config config/runtime/blue_dry_run.yaml \
  --lock /tmp/pidpendulum-motor-standby.lock \
  --socket /tmp/pidpendulum-motor-standby.sock \
  --log motor-standby.jsonl
```

The battery-unpowered test completed 100 disarmed releases and clean motor
shutdown. With the battery connected, STATUS reported 8.04 V, valid raw/state
telemetry, and zero-duty STANDBY for both requested and applied action. STOP,
restart, lease-expiry fault, RESET, and SHUTDOWN all completed without motion.
Mac replay checked 229 armed samples across two lease segments with 2.33e-9
maximum state difference and zero motor-intent violations. The same replay task
accepts this log recipe:

```sh
pixi run supervised-sensor-replay motor-standby.jsonl
```

## Open-circuit M1 scope tool

`pidpendulum_motor_scope_test` is a separate, deliberately constrained hardware
executable. It initializes librobotcontrol motor channel 1, immediately requests
channel COAST plus global STANDBY, waits two seconds, and emits exactly one 5%
DRIVE pulse for at most 100 ms before returning to STANDBY. Positive or negative
direction must be selected explicitly. Native controller duration, final duty
and slew limits, signal cleanup, backend failure fallback, and library cleanup
are all active; no Python process controls pulse duration.

The tool has no encoder, ADC, battery, current, lease, or watchdog input. Its
estimator declares synthetic zero speed solely to exercise an **open connector**
with an oscilloscope. It must never run with a motor connected and does not
constitute the production motor daemon. The command refuses to start unless the
operator supplies `--i-confirm-motor-disconnected` and a direction:

```sh
sudo ./build/hardware/beaglebone_blue/runtime/pidpendulum_motor_scope_test \
  --i-confirm-motor-disconnected --direction positive
```

The Blue motor rail is powered only from its 2-cell battery input, not USB or
the DC jack. A floating battery-powered scope may measure directly across M1;
an earth-referenced scope requires a differential probe or two ground-referenced
channels and subtraction. Never ground either H-bridge terminal through an
earth-referenced probe.

## Characterization acquisition backend

The next motor-disconnected slice composes M1 with E1/eQEP0, AI0, and battery
acquisition. It reads E1 through the verified sysfs counter rather than the
combined librobotcontrol encoder initializer, avoiding that API's PRU fault and
its ambiguous `-1` position/error return. AI0 and the battery divider use the
installed librobotcontrol ADC API. Sensor initialization precedes motor
initialization; shutdown makes M1 safe before closing acquisition resources.

DRIVE remains interlocked until the same backend has acquired an encoder count,
AI0 code, and finite battery voltage inside 6.5--8.5 V. Loss of any channel or
an out-of-window battery marks the raw sample invalid and blocks DRIVE while
preserving STANDBY authority. `ArmCharacterizationEstimator` uses the measured
1080 counts/revolution, establishes an arbitrary relative zero on its first
sample, and exposes filtered velocity only after a second sample.

The read-only target diagnostic validates acquisition without constructing a
motor backend:

```sh
sudo ./build/hardware/beaglebone_blue/runtime/\
pidpendulum_characterization_sensor_test
```

For a bounded motor-free 200 Hz pendulum-gap capture, build with
`BUILD_BEAGLEBONE_APPS=ON` and run:

```sh
build/hardware/beaglebone_blue/runtime/pidpendulum_pendulum_gap_capture \
  --seconds 30 > pen009-capture.jsonl
```

The executable buffers samples before serialization and never constructs the
motor backend. Analyze the copied trace on the Mac with `pixi run
pen009-analysis`. Raw ADC success does not imply that the wiper is on the valid
track; the floating gap produces rail-held and arbitrary intermediate values.

For a guided monotonic-rotation estimator capture, begin hanging down, hold for
3 s, turn continuously through five complete revolutions at roughly one turn
per 4 s, return exactly to down, and hold through the end of 35 s:

```sh
mkdir -p results/monotonic-rotation-positive-001
build/hardware/beaglebone_blue/runtime/pidpendulum_estimator_sensor_runtime \
  --seconds 35 > results/monotonic-rotation-positive-001/raw.jsonl
sync
```

Positive estimator motion leaves down toward the measured 9-o'clock landmark;
negative motion leaves down toward 3 o'clock. Use separate captures and never
reverse. Copy each log to the Mac and run:

```sh
pixi run monotonic-rotation-analysis CAPTURE \
  --sign positive --rotations 5 --output REPORT
```

Replace both `positive` labels with `negative` for the other direction. The
command replays raw samples through the current estimator. Primary acceptance
checks cover the cyclic ADC front end's wrap count, signed continuous angle,
material opposite steps, and pi-sized branch jumps. Estimator validity,
velocity sign, and reacquisition remain diagnostics: hand-applied torque is
absent from the plant model, so EKF behavior is not the topology oracle. Video
or an attentive counted-turn protocol remains the external monotonicity proof.

The first sensor-capable daemon is
`pidpendulum_runtime_characterize`. It accepts strict, versioned recipes,
primes encoder
velocity while DISARMED, and refuses START without a current in-range battery
sample. Native duration, arm-speed, duty, slew, lease, deadline, and cooldown
bounds remain authoritative after START. Completion or abort revokes the lease,
disarms the process, applies STANDBY, and requires a new CONFIGURE after the
cooldown; it never repeats automatically. STATUS includes raw E1/AI0/battery,
the arm estimate, priming state, elapsed DRIVE time, and completion/abort state.

Initial use remains an open-connector scope validation and therefore requires
an explicit physical assertion:

```sh
sudo ./build/hardware/beaglebone_blue/runtime/\
pidpendulum_runtime_characterize \
  --runtime-config config/runtime/blue_dry_run.yaml \
  --recipe config/motor_characterization/m1_initial_scope.yaml \
  --i-confirm-motor-disconnected
```

For the attended connected-motor bring-up only, three exact recipes are
allowlisted through the mutually exclusive
`--i-confirm-attended-connected-test-without-independent-watchdog` assertion.
The progression culminated in `m1_connected_step3.yaml`: +15% duty for 250 ms
produced -35 encoder counts at about 7.75 V, establishing installed motor
polarity `s_m = -1`. Values outside the compiled recipe envelopes fail closed;
this exception is not general authorization for arbitrary motor commands.

Add `--log results/run.jsonl` to create a new structured telemetry artifact.
The daemon refuses to overwrite an existing path. A dedicated non-real-time
thread writes metadata, every published 200 Hz record, and a final dropped-record
count; the control thread performs only a fixed-capacity, nonblocking queue
publish. Any dropped record or writer failure makes the process exit
unsuccessfully. The JSONL includes monotonic release/sample times, raw E1/AI0
and battery data, the arm estimate, requested/applied actions, lifecycle state,
faults, priming, and recipe progress. Create the parent result directory before
starting the daemon.

After shutdown, finalize the native file into the same hashed bundle layout used
by simulation:

```sh
sudo env PYTHONPATH="$PWD/python" python3 -m pidpendulum.hardware_bundle \
  --raw-log results/run-native.jsonl \
  --output results/run-bundle \
  --recipe config/motor_characterization/m1_initial_scope.yaml \
  --runtime config/runtime/blue_dry_run.yaml
```

The finalizer validates every native raw-sample, estimated-state, requested-
action, and applied-action wire encoding before copying the raw bytes to
`records.jsonl`. It rejects missing terminal records, incompatible versions,
recipe mismatch, and any dropped telemetry. `manifest.json` then records the
backend, expanded configurations, Git/platform provenance, outcome, and SHA-256
hashes. The common Python replay reader accepts both Blue and simulation
records while ignoring the Blue metadata/summary envelope records.

On the Mac, validate and render either backend with the same report command:

```sh
pixi run bundle-report \
  --bundle results/2026-12-21-m1-open-connector-run1 \
  --output results/2026-12-21-m1-open-connector-run1-report
```

The command refuses an existing output directory and verifies both manifest
hashes before decoding records. It writes `summary.json`, `report.md`, a full
`overview.png`, and an event-centered `event.png` when DRIVE samples exist.

A passing run does not authorize connecting or energizing the motor. External
current measurement and an independent cutoff/watchdog remain prerequisites for
connected-motor characterization.
