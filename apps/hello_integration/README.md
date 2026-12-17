# Python/native BeagleBone integration test

This example exercises the intended production boundary without controlling a
motor. An unprivileged Python supervisor sends bounded commands over a local
Unix-domain socket. A native C++ service owns `librobotcontrol` and the green
LED. The native service supports:

- `PING` for health and protocol-version discovery;
- `BLINK 1..10` for a bounded hardware action; and
- `SHUTDOWN` for an orderly stop.

The service rejects malformed and out-of-range commands. It turns the LED off
on normal shutdown, signals, hardware errors, and object cleanup.

## Build and dry-run test

From the repository root on the BeagleBone:

```sh
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Debug
CMAKE_BUILD_PARALLEL_LEVEL=1 cmake --build build
HELLO_LED_SERVICE="$PWD/build/apps/hello_integration/native/hello_led_service" \
  python3 -m pytest -q apps/hello_integration/python
```

The single-job build avoids exhausting the reproduced Blue's approximately
512 MiB RAM. That image has no swap configured.

The automated test starts the native service with `--dry-run`, checks valid and
invalid commands through the real socket, and shuts the service down. It does
not access hardware or require `sudo`.

## Hardware test

Start the service in one SSH terminal:

```sh
./build/apps/hello_integration/native/hello_led_service
```

Then use a second terminal for the Python supervisor:

```sh
python3 apps/hello_integration/python/hello_client.py ping
python3 apps/hello_integration/python/hello_client.py blink 5
python3 apps/hello_integration/python/hello_client.py shutdown
```

If LED access is denied, stop the process and run the native service with
`sudo`; the Python client should remain unprivileged. Production hardware code
will use a system service, dedicated runtime directory, explicit socket group,
watchdog, and stricter message framing rather than this diagnostic socket.
