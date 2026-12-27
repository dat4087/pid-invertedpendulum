# Simulator and controller implementation plan

Status: active plan. This document tracks delivery order and acceptance gates.
Durable design decisions belong in the
[simulator and controller architecture](SIMULATOR_AND_CONTROLLER_ARCHITECTURE.md);
physical setup and powered-test procedures belong in the
[bring-up guide](BRINGUP.md). Measurement status, procedures, and provenance
belong in the [characterization plan](CHARACTERIZATION_PLAN.md).

## Table of contents

1. [Working principles](#1-working-principles)
2. [Current baseline](#2-current-baseline)
3. [Phase 1: contracts and package skeleton](#3-phase-1-contracts-and-package-skeleton)
4. [Phase 2: deterministic simulator vertical slice](#4-phase-2-deterministic-simulator-vertical-slice)
5. [Phase 3: reusable native runtime](#5-phase-3-reusable-native-runtime)
6. [Phase 4: sensor-only hardware characterization](#6-phase-4-sensor-only-hardware-characterization)
7. [Phase 5: bounded motor characterization](#7-phase-5-bounded-motor-characterization)
8. [Phase 6: model identification and replay](#8-phase-6-model-identification-and-replay)
9. [Phase 7: upright stabilization](#9-phase-7-upright-stabilization)
10. [Phase 8: swing-up and capture](#10-phase-8-swing-up-and-capture)
11. [Cross-cutting acceptance gates](#11-cross-cutting-acceptance-gates)
12. [Deferred work](#12-deferred-work)

## 1. Working principles

Model identification, physical holdouts, parallel offline computation,
predictive-control research, and optional learned components follow the
[model identification and learning plan](MODEL_IDENTIFICATION_AND_LEARNING_PLAN.md).
Phase completion does not bypass the promotion gates in that plan.
Multi-workstream delivery follows the
[work planning policy](development/WORK_PLANNING_POLICY.md); experiments,
datasets, and candidates follow the other policies indexed in
[`docs/development`](development/README.md).

- Simulation, replay, and hardware use the same `RawSample`, `EstimatedState`,
  `Action`, and telemetry semantics.
- Backends own I/O and time sources; estimators and controllers never access
  hardware, sockets, plots, or wall clocks.
- The native daemon owns the physical feedback loop, safety response, output
  limits, and bounded experiment execution.
- Python owns simulation, configuration, design, analysis, visualization, and
  remote supervision. It does not stream timing-sensitive motor commands.
- Production-candidate algorithms are implemented once in dependency-light C++
  and exposed to Python for simulation and parity testing.
- Python-only algorithms may be explored in simulation but are not deployed
  until ported and parity-tested.
- Every experiment declares required I/O capabilities and explicit limits.
- Every phase produces deterministic tests, versioned configuration, and logs
  before the next phase is allowed to energize more hardware.
- Pixi is the macOS host environment and task runner. The Blue remains a native
  Debian/CMake/Ninja target and never requires Pixi.

## 2. Current baseline

Completed:

- preserved the original STM32/vendor tree on `original-STM32`;
- reduced `main` to the maintained BeagleBone project;
- documented the Blue OS, toolchain, Robot Control Library, and safe bring-up;
- established SSH-driven native builds and tests;
- added a direct native LED smoke test;
- added a Python/native Unix-socket integration test;
- added a representative 200 Hz absolute-time native loop with heartbeat,
  telemetry, dry-run backend, and LED backend;
- measured best-effort and `SCHED_FIFO` timing on the Blue;
- added development swap while retaining serial builds;
- configured Pixi, scientific dependencies, Ruff, host checks, and remote tasks.

The current `apps/` programs are executable vertical slices. They demonstrate
process ownership and timing but are not the production controller library.
Their reusable concepts will move into the directories defined by the
architecture; apps will then become thin composition and diagnostic programs.

Useful current commands:

```sh
pixi run check
pixi run build-host
pixi run remote-build
pixi run remote-test
pixi run remote-test-control-loop
pixi run remote-demo-control-loop
```

## 3. Phase 1: contracts and package skeleton

Status: complete. Native and Python contracts define versioned samples, state,
actions, fault/validity flags, timing telemetry, capabilities, and explicit
little-endian fixtures. Core backend, estimator, controller, safety, limiter,
and experiment-admission interfaces are in place. Version-1 schemas and safe
placeholder profiles cover every planned configuration class. The 200 Hz LED
service consumes the contracts and publishes shared timing/action telemetry
without changing command framing. Contract and existing integration tests pass
on both macOS ARM64 and the ARMv7 BeagleBone Blue; capability and schema tests
pass in the Pixi host environment.

### Deliverables

- Create the planned `contracts/`, `controller/`, `simulator/`, `hardware/`,
  `experiments/`, `python/pidpendulum/`, `config/`, and `tests/` skeleton.
- Define fixed native structures for raw samples, estimated state, actions,
  bridge modes, controller modes, validity/fault flags, and timing telemetry.
- Define units, coordinate signs, ranges, reset behavior, and schema versions.
- Add Python representations and explicit native/Python conversion functions.
- Define estimator, controller, backend, safety, and experiment interfaces.
- Define capability flags for motor, arm encoder, pendulum ADC, battery voltage,
  current measurement, and watchdog availability.
- Add configuration schemas for plant, calibration, controller, backend,
  experiment, scenario, and safety profiles.
- Convert the 200 Hz hello application to consume the first shared contracts
  without changing its observable behavior.

### Acceptance gate

- Native and Python contract tests pass on Mac and Blue.
- Serialization/layout golden tests detect field order, width, units, and
  version changes.
- Invalid or unavailable inputs require explicit validity flags; no missing
  sensor can appear as a plausible zero.
- A dry-run experiment is rejected when declared capabilities are absent.
- Existing LED integration and control-loop tests continue to pass.

## 4. Phase 2: deterministic simulator vertical slice

Status: complete. The `pidpendulum.simulator` package implements fixed-step
reduced Furuta mechanics, a quasi-static motor and distinct H-bridge modes,
quantized sensors and estimation, `SimBackend`, disabled and bounded controllers,
a 4 kHz/200 Hz/50 Hz deterministic runner, canonical JSON-lines bundles,
manifest hashes, replay, standard plots, and the common Pixi experiment CLI.
All parameters are recorded in each manifest. Initial GL-001 geometry,
pendulum mass, COM, and video-derived inertia now replace their original
placeholders; arm composite inertia/friction and video-derived damping remain
explicit estimates. A deterministic 0.5--8 Hz stepped-sine PWM analysis now
exports arm/pendulum fundamental gain, phase, fit residuals, extrema, and plots;
its configuration is explicitly simulation-only. The contract schema advanced
to version 2 to correct the pendulum convention to zero downward and pi upright
before simulator logs were established.

### Deliverables

- Implement a Python package importable as `pidpendulum` in the Pixi environment.
- Implement a deterministic multirate runner with separate plant, sensor/control,
  logging, and visualization rates.
- Implement initial reduced Furuta mechanics in SI units.
- Implement fixed-bus, quasi-static motor/back-EMF behavior.
- Implement distinct DRIVE, COAST, BRAKE, and STANDBY transitions.
- Implement ideal then quantized encoder and pendulum ADC models.
- Implement `SimBackend` using the common raw-sample/action contracts.
- Implement disabled-output and simple bounded test controllers.
- Write a versioned run manifest and per-control-tick canonical telemetry.
- Provide the first common experiment CLI:

```sh
pixi run experiment --backend sim \
  --config config/experiments/sim_smoke.yaml \
  --output build/sim-smoke
```

### Acceptance gate

- Identical seed and configuration produce identical logs.
- Equilibria, gravity sign, motor sign, and encoder/ADC signs have explicit tests.
- Energy is conserved within a declared tolerance in the lossless unforced case.
- Integration convergence is demonstrated as plant step size decreases.
- Saturation and all bridge modes have numeric tests.
- A generated log replays to the same raw samples and controller actions.

## 5. Phase 3: reusable native runtime

Status: in progress. The first hardware-independent slice implements an
allocation-free native mode manager, latched state safety supervisor, final
duty/slew output limiter, disabled/manual controllers, and a deterministic
single-release runtime engine. The engine consumes explicit stale-sample,
deadline, lease, and shutdown health, preserves every action-pipeline stage for
telemetry, and attempts STANDBY after backend failure. Native tests cover
fail-closed lifecycle transitions, explicit fault reset, missing and non-finite
state, upstream faults, invalid timing, duty clamping, slew limiting, and safe
controller reset. A third slice adds an injectable absolute-time scheduler,
generation/sequence-protected supervisor lease, canonical timing telemetry,
POSIX monotonic-clock adapter, single-owner process lock, and bounded no-I/O
daemon with signal-safe shutdown. A fourth slice adds the bounded versioned
local supervisor protocol, Python client, lock-free SPSC command mailbox, and
nonblocking triple-buffer telemetry with lease-expiry/replay/slow-client tests.
A fifth slice adds strict versioned runtime configuration, locked-memory and
stack preparation, fail-closed `SCHED_FIFO` setup, systemd readiness/stopping
and progress-coupled service-watchdog notification, plus inert hardened
deployment templates. These templates have not been installed or enabled, and
the production hardware daemon remains to be implemented. A sixth slice adds a
host-only pybind11 controller boundary and Python simulator adapters for the
native disabled/manual controllers. The adapter owns no control equations;
future balance and swing-up laws can therefore execute unchanged in host
simulation and the directly linked Blue daemon.

### Deliverables

- Extract scheduling, IPC, telemetry, heartbeat, and safe cleanup from
  `control_loop_hello` into `hardware/beaglebone_blue/` and controller core
  libraries.
- Replace LED-specific commands with versioned experiment/configuration commands.
- Keep IPC, file/network logging, and Python interaction off the control thread.
- Add a hardware-owner lock so only one daemon can arm output.
- Add disabled/manual controllers, estimator reset, mode manager, safety
  supervisor, and output limiter.
- Add a simulation adapter or pybind11 binding for the same native controller.
- Add native deadline, stale-sample, invalid-sensor, supervisor-lease, and
  backend-error fault paths.
- Package the daemon for manual use first, then add a reviewed systemd unit.

### Acceptance gate

- The native controller produces equivalent actions in Python simulation and
  native tests for fixed input sequences.
- No allocation, wall-clock access, socket operation, plotting, or blocking log
  write occurs in the armed control step.
- Signal, lease-expiry, IPC-failure, and backend-failure tests end in the
  configured safe output state.
- Timing telemetry reports release time, acquisition time, execution time,
  lateness, skipped periods, and applied action.
- `--require-realtime` passes under the documented capability setup and fails
  closed without required facilities.

## 6. Phase 4: sensor-only hardware characterization

Motor power remains physically disconnected.

### Deliverables

- Implement BeagleBone ADC, eQEP encoder, and battery-voltage adapters.
- Implement acquisition profiles for ADC only, encoder only, and combined
  sensor observation.
- Implement pendulum ADC multi-revolution sweep, stationary-noise,
  rail/disconnect, direction, electrical dead-zone, slip-ring artifact, and
  repeatability experiments.
- Implement arm encoder direction, counts-per-revolution, rollover, reset,
  illegal-rate, and cable-movement experiments.
- Store calibration profiles with units, uncertainty, hardware identity,
  measurement date, method, and content hash.
- Run equivalent simulated experiments and produce comparable reports.

### Acceptance gate

- The daemon refuses every profile whose required channels are invalid.
- Downward/upright angle, polarity, usable ADC range, noise, and dead regions are
  measured rather than copied from STM32 constants.
- Encoder polarity and counts per arm revolution are measured and repeatable.
- Sensor-only hardware logs replay through both Python and native estimators.
- Motor output remains physically disconnected and software-disabled throughout.

## 7. Phase 5: bounded motor characterization

This phase begins only after the powered-test gates in the
[bring-up guide](BRINGUP.md) pass.

Status: in progress. The first motor-disconnected slice adds an allocation-free
native one-shot pulse with immutable duty, cumulative DRIVE duration, arm-speed
trip, sticky completion/abort, and a non-DRIVE terminal mode. The Blue dry-run
daemon exercises a compiled-in 5%/100 ms recipe through lifecycle, lease,
scheduler, limiter, telemetry, and supervisor IPC. Unit and process-integration
tests prove the pulse expires without a Python STOP and cannot resume without a
disarmed reset. No librobotcontrol motor backend exists yet, so this slice
cannot energize M1 and does not satisfy the powered-test gate.

The second motor-disconnected slice adds a mock-tested M1 backend mapping
DRIVE, COAST, BRAKE, and global STANDBY onto librobotcontrol. Every malformed
action or failed library call attempts COAST followed by global STANDBY. A
separate scope-only executable owns a fixed 5%/100 ms open-circuit pulse and
requires explicit motor-disconnected confirmation. It intentionally uses
synthetic zero speed and has no battery/current/watchdog acquisition, so it is
not authorized for a connected motor or credited as the production backend.

The third motor-disconnected slice adds a composed acquisition backend for the
verified E1 sysfs counter, AI0, and battery divider. It initializes sensors
before M1, makes M1 safe before sensor cleanup, blocks DRIVE until a complete
same-process sample reports 6.5--8.5 V, and provides a two-sample 1080-count/rev
arm estimator with filtered velocity. Host mocks and a read-only Blue diagnostic
cover this path. The following slice selects it in a bounded daemon; this
acquisition work alone does not authorize a connected motor.

The fourth motor-disconnected slice adds a strict, versioned M1 recipe and the
supervisor-owned `pidpendulum_runtime_characterize` daemon. It primes E1
velocity while disarmed, gates START on complete in-window battery data, and
enforces native pulse duration, arm speed, duty, slew, lease, deadline, and
cooldown bounds. It auto-disarms after one completion or abort and exports raw
sensor, estimate, battery, elapsed DRIVE, and terminal state through PDP/1
telemetry. The executable still requires explicit motor-disconnected
confirmation; target build and open-connector validation are required before
this slice is considered complete, and neither authorizes a connected motor.

Open-connector validation has now confirmed repeated visible M1 pulse streams,
the 0 V START interlock, exact 100 ms native expiry, automatic disarm, and
non-repetition without CONFIGURE. A fixed-capacity SPSC telemetry queue and
non-real-time JSONL writer now let target experiments retain raw
sensor, estimate, action, timing, lifecycle, fault, and recipe evidence without
filesystem access in the 200 Hz control owner.

The shared bundle slice gives simulation and Blue the same version-1 manifest
and telemetry envelope. Both retain version-2 raw/state/action wire contracts,
exact-byte record and expanded-configuration SHA-256 hashes, provenance,
timebase, backend identity, and outcome. The Blue finalizer rejects dropped,
incomplete, or incompatible native evidence, and cross-language tests prove its
output replays through the same Python reader as simulation.

A simulation-only candidate for the first motor-connected pulse now reduces
authority to 2% for 50 ms and evaluates it at the recipe's maximum 8.5 V using
the empirical 3.95 ohm winding resistance and 0.0107 SI motor constants. It
does not enable a connected-motor daemon mode. Read-only target inspection also
reconfirmed the inactive OMAP/softdog baseline; deliberately starving watchdog0
remains blocked on an approved reboot/recovery setup and independent motor-power
disconnect.

A portable connected-test admission contract now evaluates the candidate
recipe separately from bench evidence. It independently denies excessive
recipe authority, an unrestrained mechanism, inaccessible E-stop, a missing or
greater-than-1 A fuse, absent/undersized current instrumentation, and an
untested/slow/targetless external watchdog. Fault-injection tests protect every
denial. The contract is intentionally not exposed as a daemon command-line
mode: verified evidence values and their experiment-manifest representation are
still missing.

The no-I/O daemon has also passed a transient systemd service-watchdog test:
after READY and advancing keepalives were observed, SIGSTOP caused
`Result=watchdog` and SIGABRT with no restart. This does not satisfy the OMAP or
external power-watchdog acceptance gates because both cover different failure
domains.

### Deliverables

- Implement the `librobotcontrol` M1 backend with explicit DRIVE, COAST, BRAKE,
  and STANDBY semantics.
- Implement native bounded pulse, step sequence, direction, coast/brake, and
  conservative chirp recipes.
- Require duration, duty, slew, arm-speed, encoder-rate, bus-voltage, heartbeat,
  and cooldown bounds for every powered recipe.
- Log requested and applied actions separately.
- Integrate external current observations into experiment records.
- Add simulated versions of each recipe before its first hardware execution.

### Acceptance gate

- A Python disconnect cannot extend a pulse beyond its native bound.
- Every injected fault turns output safe within its numeric response-time limit.
- Motor and encoder signs agree with the coordinate convention.
- Both directions and every bridge mode are tested at conservative energy.
- No prolonged stall test is used.
- All runs have complete manifests and synchronized external measurements.

## 8. Phase 6: model identification and replay

### Deliverables

- Fit motor resistance, back-EMF/torque constant, effective gear ratio,
  inertia, friction, driver loss, and supply resistance with uncertainty.
- Add coupled free-decay and low-energy motion experiments.
- Fit pendulum damping and uncertain mechanical parameters using training runs.
- Validate against withheld runs and multiple directions.
- Add `ReplayBackend` for both Python and native estimators/controllers.
- Generate comparison reports using the same plotting code for simulation,
  replay, and hardware logs.

### Acceptance gate

- Parameters include provenance and uncertainty, not only point estimates.
- Withheld trajectory residuals meet declared metrics and show no unexplained
  structured bias large enough to invalidate controller design.
- Replay begins from a reset/checkpoint and reproduces estimator/controller
  state transitions within declared tolerances.
- Characterized profiles are immutable and content-addressed.

## 9. Phase 7: upright stabilization

Status: the first simulation slice now includes upright linearization, exact-ZOH
discrete LQR design, an 8 Hz timestamp-aware filtered finite-difference
estimator, and nominal nonlinear capture evaluation from 1--15 degrees. The
first signed uncertainty/delay/fault sweep shows
failures under pendulum-inertia error, sensor noise, observation delay, weak
drive at large offsets, and combined adverse assumptions. The nominal result is
therefore not a robust capture-region claim. A subsequent position-only
steady-state observer passes every current ±5 degree robustness case while
±15 degree adverse cases still fail. Final-window RMS current, RMS duty change,
reversal rate, and saturation gates now prevent settling alone from concealing
actuator chatter. Observer covariance, activity thresholds, and uncertainty
bounds remain provisional. The observer and LQR now have an allocation-free
native C++ implementation with sample-by-sample Python parity; Blue daemon
selection and hardware adapters remain absent, and no hardware balance
operation is authorized.

### Deliverables

- Implement filtered finite-difference velocity estimation.
- Linearize the characterized nonlinear model around upright.
- Design and independently validate LQR or pole-placement gains.
- Implement native LQR balance and arm-centering modules.
- Add capture eligibility checks without automatic swing-up.
- Run nonlinear uncertainty, saturation, delay, noise, voltage, and disturbance
  scenarios in simulation.
- Test on hardware only from a manually supported near-upright condition with
  reduced authority and an operator at the cutoff.

### Acceptance gate

- Controllability, eigenvalue, sign, units, and discretization tests pass.
- Native binding and hardware daemon use the same controller source.
- Simulation meets numeric settling, RMS error, travel, duty, and recovery gates
  across the approved uncertainty envelope.
- Hardware responses are compared with matching simulations after every run.
- Authority is increased only through versioned configuration changes.

## 10. Phase 8: swing-up and capture

Status: the original simulation-only, no-balance energy-shaping sweep remains
as a reproducible baseline and does not reach capture. A separate provisional
hybrid controller now completes nominal downward-rest swing-up, a hysteretic
three-release CAPTURE dwell, and handoff to either the Python or native C++
observer/LQR. Its far-field energy target is an empirically tuned 1.5 times the
pendulum upright energy, returning to the physical target inside 30 degrees;
signed energy error removes excess energy near capture. The nominal native
balance run first enters capture near 2.085 s, reaches BALANCE near 2.095 s,
finishes below 1 degree error, and stays below the configured 1 A modeled-current
gate. Peak simulated arm speed is about 7.86 rad/s. This is one nominal modeled
trajectory, not a robustness result or hardware authorization. The swing-up
law, hybrid supervisor, and capture policy are still Python-only; only the
balance child has a deployable C++ implementation.

The first fixed-controller native-balance hybrid sensitivity sweep passes 11
of 17 versioned cases. It fails for pendulum inertia -20%, both ±15% pendulum
mass cases, weak-drive/6.5 V operation, 10 ms observation delay, and combined
adverse assumptions. Noise, a 0.3 rad sensor dead zone, periodic two-tick
dropout, 5 ms delay, arm-inertia and damping bounds, and the configured release
perturbation pass. These engineering bounds are not characterized
distributions. Time-localized bumps, continuous jitter, bus sag, temperature,
and repeated capture attempts remain gaps, so the approved-envelope gate stays
open.

### Deliverables

- Implement energy estimation consistent with the selected plant model.
- Implement energy-based swing-up with arm centering and saturation handling.
- Implement hysteretic SWING_UP/CAPTURE/BALANCE transitions.
- Add abort paths for excessive angle rate, voltage/current proxy,
  timing faults, invalid sensors, and failed capture.
- Validate no-capture swing motion before enabling capture.
- Add one approved mass configuration at a time.

### Acceptance gate

- Swing-up sign and energy flow are verified independently.
- Capture succeeds at the declared rate without exceeding any safety envelope
  across the approved simulation uncertainty set.
- Boundary chatter and repeated unsafe capture attempts are prevented.
- Hardware progression follows the exact order in the bring-up guide.
- Every added mass has its own characterized plant and acceptance profile.

## 11. Cross-cutting acceptance gates

Every phase must maintain:

- warning-clean native builds on the Blue;
- `pixi run check` on the Mac;
- serial Blue builds to avoid memory exhaustion;
- deterministic unit and scenario tests;
- PII-free committed documentation and configuration;
- no secrets, local credentials, generated environments, logs, or results in
  Git;
- explicit schema/configuration versions and Git commit in every run;
- safe output on normal shutdown, signal, exception, timeout, and process loss;
- independent review before expanding powered-test authority.

Useful workflow targets will converge on:

```sh
pixi run check
pixi run experiment --backend sim --config <experiment.yaml>
pixi run remote-build
pixi run experiment --backend blue --config <experiment.yaml>
pixi run experiment --backend replay --log <run-directory>
```

## 12. Deferred work

The following remain deferred until measurement or residual evidence requires
them:

- full motor inductive dynamics in the default fast iteration model (a
  simulation-only five-state acceleration/reversal analysis now exists);
- detailed battery SOC and thermal models;
- Stribeck friction;
- EKF or nonlinear observer;
- nonlinear MPC;
- PRU-owned acquisition or actuation timing;
- compliant impact/hard-stop dynamics;
- full rigid-body inertia tensors for large or off-axis added masses;
- photorealistic visualization;
- autonomous operation without an operator at the physical cutoff.
