# Native controller core

This directory contains dependency-light, allocation-free components intended
to run inside the future BeagleBone Blue control daemon and in host-native
tests. It does not access hardware, clocks, IPC, files, or logging.

The optional `python/native_controller_bindings.cpp` target exposes these same
C++ controller classes to host simulation through pybind11. The thin
`pidpendulum.native_controller` adapter converts shared contracts; it contains
no controller equations. `BUILD_PYTHON_BINDINGS` is enabled by the Pixi host
task and remains off in native Blue builds, so Python is never embedded in the
real-time daemon.

The Phase 3 foundation is in `include/pidpendulum/runtime.hpp`:

- `ModeManager` owns boot, disarmed, armed-manual, fault, and shutdown process
  lifecycle. Faults latch until an explicit authorized reset while safe.
- `StateSafetySupervisor` verifies schema, required validity, finite state
  values, upstream faults, and an optional absolute pendulum-rate boundary. Any
  failure returns the configured non-DRIVE safe action and remains latched until
  reset. The Blue profile sets the rate boundary to 27 rad/s.
- `DutyOutputLimiter` applies the final duty clamp and duty-per-second slew
  limit. Non-DRIVE output resets its history so later arming ramps from zero.
- `DisabledController` always requests STANDBY.
- `ManualController` provides a bounded-test request source; its output is only
  intent and must still pass through lifecycle authorization, safety, and the
  output limiter.
- `BoundedPulseController` owns an immutable one-shot duty, cumulative DRIVE
  duration, arm-speed trip, and terminal bridge mode. Completion or abort is
  sticky until a disarmed reset, so loss of Python/IPC cannot extend a pulse.
- `RuntimeEngine` composes one deterministic release and exposes raw, estimated,
  requested, authorized, permitted, attempted, and applied values for telemetry.
  Scheduler health is supplied explicitly; the engine owns no clock or thread.
- `AbsolutePeriodicScheduler` uses injected monotonic time, preserves absolute
  phase, and reports/skips whole missed periods without catch-up bursts.
- `SupervisorLease` accepts only a strictly newer generation and renewal
  sequence, uses checked monotonic expiry arithmetic, and cannot be revived
  after expiration or explicit revocation.
- `ScheduledRuntime` converts scheduler lateness and lease state into runtime
  health while filling the shared `TimingTelemetry` contract.
- `SupervisorCommandMailbox` transfers a bounded FIFO of parsed intent from one
  IPC producer to the control consumer without locks or allocation.
- `SupervisorTelemetryExchange` uses three fixed records so the control writer
  always has a slot that is neither published nor held by the IPC reader.

The Phase 7 upright controller is in
`include/pidpendulum/balance_controller.hpp`. It copies reviewed `A`, `B`, `L`,
and `K` matrices into fixed-size storage before a run, then performs the
position-only observer update, LQR feedback, local-region checks, duty clamp,
and slew limit without allocation. Host parity tests replay 500 identical
samples through the Python reference and this deployable C++ class, comparing
every observer state, requested voltage, action mode, duty, and abort state.
The native class is not yet selected by the Blue daemon and grants no hardware
authority by its presence in the build.

After `pixi run build-host`, host simulation and visualization select the C++
implementation with `controller_implementation="native"` or the animation
option `--controller native`. Python continues to own the nonlinear plant,
sensors, metrics, and rendering. The native selection now executes the signed
energy shaper, SWING_UP/CAPTURE/BALANCE supervisor, capture dwell, and
observer/LQR child together in C++; Python only copies fixed configuration and
records returned modes for analysis. Fixed-state replay checks the energy law
against its Python reference, while native unit tests cover hysteresis, dwell,
handoff, capture loss, invalid rates, and sticky faults.

The complete native controller is selected only by the Blue sensor-shadow
target. That executable links no motor backend and forces final STANDBY, so the
controller grants no hardware authority merely by compiling or evaluating.
The native runtime nevertheless enforces the independent 27 rad/s pendulum-rate
envelope before its limiter/backend, so a future controller cannot bypass that
boundary merely by omitting its own check.

The required native pipeline order is:

```text
controller request
  -> mode-manager authorization
  -> safety-supervisor filter
  -> output limiter
  -> backend apply
```

None of these software layers constitutes motor-current protection or an
independent hardware watchdog. The bounded pulse now runs in the no-I/O daemon
for scheduler, lease, and supervisor integration tests, but the librobotcontrol
backend and physical cutoff remain incomplete. Powered motion is still deferred.
