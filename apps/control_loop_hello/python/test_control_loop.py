"""Integration tests for the 200 Hz native loop and Python supervisor.

The executable runs with a no-I/O backend, but everything else is real: a
native process, absolute-time loop, IPC thread, socket framing, atomics,
telemetry, heartbeat state machine, and Python client. Tests intentionally use
generous timing windows because CI and an interactive BeagleBone are not hard
real-time test environments.
"""

import os
import pathlib
import subprocess
import time

import pytest
from control_loop_client import parse_status, run_supervised, send_command


def wait_for_socket(socket_path, process, timeout_s=5.0):
    """Wait for IPC readiness and surface native startup output on failure."""
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if socket_path.exists():
            return
        if process.poll() is not None:
            output, _ = process.communicate()
            pytest.fail(f"native service exited early:\n{output}")
        time.sleep(0.05)
    pytest.fail("native service did not create its socket")


def wait_for_state(expected, socket_path, timeout_s=2.0):
    """Poll telemetry for a native state transition with a bounded wait."""
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        status = parse_status(send_command("STATUS", str(socket_path)))
        if status["state"] == expected:
            return status
        time.sleep(0.02)
    pytest.fail(f"service did not enter state {expected}")


def test_200_hz_loop_supervision_and_timeout(tmp_path):
    """Verify timing, supervision, safe states, validation, and shutdown."""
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

        # Over 120 ms a 200 Hz loop should advance about 24 ticks. The broad
        # 15..35 bound detects a wrong period without making scheduler jitter a
        # source of flaky tests.
        initial = parse_status(send_command("PING", str(socket_path)))
        assert initial["period_us"] == "5000"
        # Shared TimingTelemetry is projected into the existing text protocol
        # without changing command framing or the original fields.
        assert int(initial["last_late_us"]) >= 0
        assert int(initial["execution_us"]) >= 0
        assert int(initial["skipped"]) >= 0
        assert initial["bridge"] == "0"
        assert float(initial["duty"]) == 0.0
        initial_ticks = int(initial["ticks"])
        time.sleep(0.12)
        later = parse_status(send_command("STATUS", str(socket_path)))
        tick_delta = int(later["ticks"]) - initial_ticks
        assert 15 <= tick_delta <= 35

        # First prove that silence from Python expires native authority and
        # forces both state and output to their safe values.
        assert send_command("START", str(socket_path)) == "OK start_requested"
        active = wait_for_state("ACTIVE", socket_path)
        assert active["led"] in ("0", "1")
        assert active["bridge"] == "3"
        assert float(active["duty"]) == 1.0

        timed_out = wait_for_state("DISARMED", socket_path, timeout_s=2.0)
        assert timed_out["reason"] == "heartbeat_timeout"
        assert timed_out["led"] == "0"
        assert timed_out["bridge"] == "0"
        assert float(timed_out["duty"]) == 0.0

        # Then exercise explicit heartbeat and STOP transitions.
        assert send_command("START", str(socket_path)) == "OK start_requested"
        assert send_command("HEARTBEAT", str(socket_path)) == "OK heartbeat"
        wait_for_state("ACTIVE", socket_path)
        assert send_command("STOP", str(socket_path)) == "OK stop_requested"
        stopped = wait_for_state("DISARMED", socket_path)
        assert stopped["led"] == "0"

        # Test the higher-level helper, including its wait for confirmed stop.
        supervised = run_supervised(0.2, str(socket_path))
        assert supervised["state"] == "DISARMED"
        assert supervised["reason"] == "user_request"
        assert supervised["led"] == "0"

        # Malformed input must be rejected without terminating the service.
        error = send_command("NOT_A_COMMAND", str(socket_path))
        assert error.startswith("ERR ")
        assert send_command("SHUTDOWN", str(socket_path)) == ("OK shutdown_requested")
        assert process.wait(timeout=5.0) == 0
    finally:
        # SHUTDOWN is the normal path; terminate is a test isolation fallback
        # that prevents one failed assertion from leaking into later tests.
        if process.poll() is None:
            process.terminate()
            process.wait(timeout=5.0)
