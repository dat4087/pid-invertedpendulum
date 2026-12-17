"""Integration tests for the 200 Hz native loop and Python supervisor."""

import os
import pathlib
import subprocess
import time

import pytest

from control_loop_client import parse_status, run_supervised, send_command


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


def wait_for_state(expected, socket_path, timeout_s=2.0):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        status = parse_status(send_command("STATUS", str(socket_path)))
        if status["state"] == expected:
            return status
        time.sleep(0.02)
    pytest.fail("service did not enter state {}".format(expected))


def test_200_hz_loop_supervision_and_timeout(tmp_path):
    service = os.environ.get("CONTROL_LOOP_HELLO_SERVICE")
    if not service:
        pytest.skip("set CONTROL_LOOP_HELLO_SERVICE to the native executable")

    socket_path = tmp_path / "control.sock"
    process = subprocess.Popen(
        [service, "--dry-run", "--socket", str(socket_path)],
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        universal_newlines=True,
    )

    try:
        wait_for_socket(pathlib.Path(socket_path), process)

        initial = parse_status(send_command("PING", str(socket_path)))
        assert initial["period_us"] == "5000"
        initial_ticks = int(initial["ticks"])
        time.sleep(0.12)
        later = parse_status(send_command("STATUS", str(socket_path)))
        tick_delta = int(later["ticks"]) - initial_ticks
        assert 15 <= tick_delta <= 35

        assert send_command("START", str(socket_path)) == "OK start_requested"
        active = wait_for_state("ACTIVE", socket_path)
        assert active["led"] in ("0", "1")

        timed_out = wait_for_state("DISARMED", socket_path, timeout_s=2.0)
        assert timed_out["reason"] == "heartbeat_timeout"
        assert timed_out["led"] == "0"

        assert send_command("START", str(socket_path)) == "OK start_requested"
        assert send_command("HEARTBEAT", str(socket_path)) == "OK heartbeat"
        wait_for_state("ACTIVE", socket_path)
        assert send_command("STOP", str(socket_path)) == "OK stop_requested"
        stopped = wait_for_state("DISARMED", socket_path)
        assert stopped["led"] == "0"

        supervised = run_supervised(0.2, str(socket_path))
        assert supervised["state"] == "DISARMED"
        assert supervised["reason"] == "user_request"
        assert supervised["led"] == "0"

        error = send_command("NOT_A_COMMAND", str(socket_path))
        assert error.startswith("ERR ")
        assert send_command("SHUTDOWN", str(socket_path)) == (
            "OK shutdown_requested"
        )
        assert process.wait(timeout=5.0) == 0
    finally:
        if process.poll() is None:
            process.terminate()
            process.wait(timeout=5.0)
