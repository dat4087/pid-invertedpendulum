"""Dry-run integration test for the Python/native hello-world boundary."""

import os
import pathlib
import subprocess
import time

import pytest

from hello_client import send_command


def wait_for_socket(socket_path, process, timeout_s=5.0):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if socket_path.exists():
            return
        if process.poll() is not None:
            output, _ = process.communicate()
            pytest.fail("native service exited early:\n{}".format(output))
        time.sleep(0.05)
    pytest.fail("native service did not create its socket")


def test_python_to_native_protocol(tmp_path):
    service = os.environ.get("HELLO_LED_SERVICE")
    if not service:
        pytest.skip("set HELLO_LED_SERVICE to the native executable")

    socket_path = tmp_path / "hello.sock"
    process = subprocess.Popen(
        [service, "--dry-run", "--socket", str(socket_path)],
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        universal_newlines=True,
    )

    try:
        wait_for_socket(pathlib.Path(socket_path), process)
        assert send_command("PING", str(socket_path)) == "OK hello-led-service 1"
        assert send_command("BLINK 2", str(socket_path)) == "OK blink 2"
        assert send_command("BLINK 0", str(socket_path)).startswith("ERR ")
        assert send_command("NOT_A_COMMAND", str(socket_path)).startswith("ERR ")
        assert send_command("SHUTDOWN", str(socket_path)) == "OK shutdown"
        assert process.wait(timeout=5.0) == 0
    finally:
        if process.poll() is None:
            process.terminate()
            process.wait(timeout=5.0)
