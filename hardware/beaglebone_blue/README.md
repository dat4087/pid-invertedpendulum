# BeagleBone Blue hardware runtime

This directory contains BeagleBone-specific process-boundary components. The
production motor backend remains future work; the earlier LED vertical slice
remains under `apps/control_loop_hello` during extraction.

`runtime/` currently provides:

- `PosixMonotonicClock`, which implements absolute `CLOCK_MONOTONIC` releases;
- `ProcessOwnerLock`, a nonblocking advisory lock preventing concurrent backend
  ownership;
- strict version-1 runtime-profile parsing, locked-memory/stack preparation,
  and fail-closed `SCHED_FIFO` setup;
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
