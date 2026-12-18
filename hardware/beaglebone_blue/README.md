# BeagleBone Blue hardware runtime

This directory contains BeagleBone-specific process-boundary components. The
production motor backend and IPC remain future Phase 3/4 work; the earlier LED
vertical slice remains under `apps/control_loop_hello` during extraction.

`runtime/` currently provides:

- `PosixMonotonicClock`, which implements absolute `CLOCK_MONOTONIC` releases;
- `ProcessOwnerLock`, a nonblocking advisory lock preventing concurrent backend
  ownership; and
- `pidpendulum_runtime_dry_run`, a bounded 200 Hz no-I/O daemon skeleton that
  exercises scheduling, lease renewal, runtime telemetry, signal cleanup, and
  safe shutdown without initializing `librobotcontrol`.

The dry-run executable emulates lease renewals internally only for diagnostic
testing. It cannot authorize real hardware, and its protocol must not be reused
as the production supervisor IPC boundary.
