# Inert systemd deployment package

These files package the no-I/O Phase 3 runtime for review. Nothing in this
directory enables a service or opens `/dev/watchdog0` automatically.

`pidpendulum-runtime-dry-run.service`:

- starts only the dry-run backend;
- requires `SCHED_FIFO` and locked memory;
- runs as a dedicated unprivileged `pidpendulum` service account;
- grants only `CAP_SYS_NICE` and `CAP_IPC_LOCK`;
- uses `/run/pidpendulum` for its socket and owner lock;
- receives service-watchdog notifications only while control telemetry advances;
- limits restart bursts and begins DISARMED after every restart; and
- denies hardware devices through `DevicePolicy=closed`.

The service assumes these reviewed installation paths:

```text
/usr/local/libexec/pidpendulum_runtime_dry_run
/etc/pidpendulum/runtime.yaml
/etc/systemd/system/pidpendulum-runtime-dry-run.service
```

Before enabling it, create the non-login service account, copy the binary and
configuration with root ownership, run `systemd-analyze verify`, and execute the
dry-run lease, signal, hang, restart-limit, and reboot-recovery tests in the
bring-up guide. Installation and `daemon-reload` do not imply enablement.

`90-pidpendulum-hardware-watchdog.conf.example` is intentionally inert. Do not
uncomment or install active `RuntimeWatchdogSec` settings until reset timing,
M1 boot/reset output, filesystem recovery, and physical access have been
reviewed. systemd must be the sole eventual owner of `/dev/watchdog0`.
