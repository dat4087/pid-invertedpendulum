# 200 Hz control-loop hello world

This application is the smallest executable version of the intended pendulum
architecture. The output is a green LED rather than a motor, but responsibility
is divided as it will be in the controller:

```text
Python supervisor
  configuration, heartbeat, commands, telemetry
                    |
             Unix-domain socket
                    |
Native C++ service
  IPC thread       200 Hz absolute-time control thread
                          |
                    output backend
                          |
                  librobotcontrol -> LED
```

The native loop uses `CLOCK_MONOTONIC` and
`clock_nanosleep(..., TIMER_ABSTIME, ...)` with a 5 ms period. It attempts
`SCHED_FIFO` priority 50 and `mlockall()`, records missed deadlines and maximum
lateness, and exposes those measurements through `STATUS`. The loop, not
Python, owns the output.

`START` enables a one-second LED blink pattern only while Python supplies a
heartbeat at least once per second. A lost supervisor heartbeat disarms the
output and turns the LED off. `STOP`, `SHUTDOWN`, signals, backend errors, and
object cleanup also leave the output off.

## Build and automated dry-run test

From the repository root on the BeagleBone:

```sh
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Debug
CMAKE_BUILD_PARALLEL_LEVEL=1 cmake --build build
CONTROL_LOOP_HELLO_SERVICE="$PWD/build/apps/control_loop_hello/native/control_loop_hello_service" \
  python3 -m pytest -q apps/control_loop_hello/python
```

The single-job build avoids exhausting the reproduced Blue's approximately
512 MiB RAM. That image has no swap configured; a clean parallel build has been
observed to make the board unresponsive.

The test verifies the nominal 200 Hz tick rate, command/state transitions,
invalid-command rejection, heartbeat timeout, safe output state, telemetry, and
orderly shutdown without accessing hardware.

## Hardware demonstration

Start the native service in one terminal:

```sh
./build/apps/control_loop_hello/native/control_loop_hello_service
```

Run the higher-level supervisor in another terminal:

```sh
python3 apps/control_loop_hello/python/control_loop_client.py ping
python3 apps/control_loop_hello/python/control_loop_client.py run 5
python3 apps/control_loop_hello/python/control_loop_client.py status
python3 apps/control_loop_hello/python/control_loop_client.py shutdown
```

During `run 5`, Python maintains the heartbeat while the native 200 Hz loop
blinks the LED. The status response reports loop ticks, deadline misses,
maximum observed lateness, real-time scheduling, memory locking, state, stop
reason, and output state.

For a bench-only timing test, grant only the two Linux capabilities needed by
the native executable, then use `--require-realtime`. This keeps the Python
supervisor and native service under the unprivileged development account while
making startup fail unless both `SCHED_FIFO` and memory locking succeed:

```sh
sudo /sbin/setcap cap_sys_nice,cap_ipc_lock=ep \
  ./build/apps/control_loop_hello/native/control_loop_hello_service
/sbin/getcap ./build/apps/control_loop_hello/native/control_loop_hello_service
./build/apps/control_loop_hello/native/control_loop_hello_service \
  --require-realtime
```

Rebuilding the executable may clear its capabilities. Inspect them with
`/sbin/getcap` and remove them when the test is complete with
`sudo /sbin/setcap -r`. Production will assign privileges through a reviewed
systemd service instead of modifying the build artifact.

The diagnostic socket currently inherits the service account's permissions.
The production daemon will use a systemd-managed runtime directory, explicit
socket group, independent watchdog, canonical binary contracts, nonblocking
telemetry, and pendulum-specific safety limits.
