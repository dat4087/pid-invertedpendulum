# BeagleBone Blue hardware runtime

This directory contains BeagleBone-specific process-boundary components. The
production motor backend and IPC remain future Phase 3/4 work; the earlier LED
vertical slice remains under `apps/control_loop_hello` during extraction.

`runtime/` currently provides:

- `PosixMonotonicClock`, which implements absolute `CLOCK_MONOTONIC` releases;
- `ProcessOwnerLock`, a nonblocking advisory lock preventing concurrent backend
  ownership; and
- `pidpendulum_runtime_dry_run`, a bounded 200 Hz no-I/O daemon skeleton that
  exercises scheduling, externally renewed leases, runtime telemetry, signal
  cleanup, and safe shutdown without initializing `librobotcontrol`.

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

This daemon still cannot authorize real hardware. `CONFIGURE` selects only a
compiled-in no-I/O diagnostic request; motor-capable configuration remains
deferred until versioned profiles and hardware adapters are implemented.
