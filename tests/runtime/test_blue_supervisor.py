"""Dry-run integration tests for supervisor IPC, leases, and fault recovery."""

import json
import os
import pathlib
import socket
import subprocess
import time
import uuid

import pytest
from pidpendulum.blue_supervisor import BlueSupervisorClient, SupervisorProtocolError

RUNTIME_BINARY = os.environ.get("PIDPENDULUM_RUNTIME_DRY_RUN")
pytestmark = pytest.mark.skipif(
    not RUNTIME_BINARY, reason="native dry-run runtime binary is not configured"
)


def _wait_until(predicate, timeout_s=2.0):
    """Poll bounded asynchronous daemon state without assuming one tick latency."""
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        value = predicate()
        if value:
            return value
        time.sleep(0.01)
    raise AssertionError("timed out waiting for native runtime state")


def _raw_request(socket_path, payload):
    """Send deliberately malformed framing without the validated Python client."""
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as connection:
        connection.settimeout(1.0)
        connection.connect(str(socket_path))
        connection.sendall(payload)
        response = bytearray()
        while not response.endswith(b"\n"):
            block = connection.recv(256)
            if not block:
                break
            response.extend(block)
    return response.decode("ascii").strip()


@pytest.fixture
def dry_runtime(tmp_path):
    """Launch an isolated long-running no-I/O daemon and guarantee termination."""
    socket_path = pathlib.Path("/tmp") / (
        f"pidp-runtime-{os.getpid()}-{uuid.uuid4().hex[:8]}.sock"
    )
    lock_path = tmp_path / "runtime.lock"
    process = subprocess.Popen(
        [
            RUNTIME_BINARY,
            "--ticks",
            "100000",
            "--lock",
            str(lock_path),
            "--socket",
            str(socket_path),
        ],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    _wait_until(lambda: socket_path.exists() or process.poll() is not None)
    if process.poll() is not None:
        raise AssertionError(process.stderr.read())
    try:
        yield process, socket_path, lock_path
    finally:
        if process.poll() is None:
            process.terminate()
            process.wait(timeout=2.0)
        try:
            socket_path.unlink()
        except FileNotFoundError:
            pass


def test_supervisor_lease_expiry_replay_and_explicit_recovery(dry_runtime):
    """Prove lease loss safes output and neither replay nor reset can auto-arm."""
    process, socket_path, _lock_path = dry_runtime
    client = BlueSupervisorClient(socket_path)
    assert client.status()["state"] == "DISARMED"
    client.configure()
    _wait_until(lambda: client.status()["configured"] == "1")
    client.start(1)
    _wait_until(lambda: client.status()["state"] == "ARMED_MANUAL")
    client.renew(1, 1)

    # A partial client occupies only the IPC thread for its 200 ms timeout. The
    # control sequence must continue advancing independently during that delay.
    before = int(client.status()["control_sequence"])
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as slow:
        slow.connect(str(socket_path))
        slow.sendall(b"PDP/1 STAT")
        time.sleep(0.25)
    after = int(client.status()["control_sequence"])
    assert after > before

    _wait_until(lambda: client.status()["state"] == "FAULT", timeout_s=1.0)
    faulted = client.status()
    assert int(faulted["faults"]) & 16  # Fault::supervisor_expired
    assert faulted["applied_bridge"] == "0"  # BridgeMode::standby

    client.reset_fault()

    def recovered_status():
        """Return telemetry only after explicit reset reaches DISARMED."""
        status = client.status()
        return status if status["state"] == "DISARMED" else None

    recovered = _wait_until(recovered_status)
    assert recovered["configured"] == "0"
    client.start(1)  # queued but rejected as a replayed generation
    time.sleep(0.02)
    assert client.status()["state"] == "DISARMED"
    client.configure()
    _wait_until(lambda: client.status()["configured"] == "1")
    client.start(2)
    _wait_until(lambda: client.status()["state"] == "ARMED_MANUAL")
    client.stop()
    _wait_until(lambda: client.status()["state"] == "DISARMED")
    # Ordinary STOP preserves validated configuration but resets controller
    # memory; a fresh generation must reapply that configuration before arming.
    client.start(3)
    _wait_until(lambda: client.status()["state"] == "ARMED_MANUAL")
    client.stop()
    _wait_until(lambda: client.status()["state"] == "DISARMED")

    client.shutdown()
    assert process.wait(timeout=2.0) == 0


def test_protocol_rejects_malformed_oversized_and_signed_identity(dry_runtime):
    """Reject unversioned, oversized, and signed tokens before command publication."""
    _process, socket_path, _lock_path = dry_runtime
    assert _raw_request(socket_path, b"STATUS\n") == "ERR protocol"
    assert _raw_request(socket_path, b"PDP/1 START -1\n") == "ERR syntax"
    assert _raw_request(socket_path, b"PDP/1 " + b"X" * 300) == "ERR framing"
    client = BlueSupervisorClient(socket_path)
    with pytest.raises(SupervisorProtocolError):
        client.request("START -1")


def test_native_characterization_pulse_expires_without_supervisor_stop(dry_runtime):
    """Prove native elapsed time ends DRIVE while the lease remains valid.

    The dry-run recipe requests 5% duty for at most 100 ms. Python deliberately
    sends no STOP during that interval, protecting the requirement that a hung
    or disconnected client cannot extend a physical characterization pulse.
    """
    _process, socket_path, _lock_path = dry_runtime
    client = BlueSupervisorClient(socket_path)
    client.configure()
    _wait_until(lambda: client.status()["configured"] == "1")
    client.start(1)

    def active_status():
        """Return telemetry after the bounded native recipe requests DRIVE."""
        status = client.status()
        return status if status["requested_bridge"] == "3" else None

    active = _wait_until(active_status)
    assert float(active["requested_duty"]) == pytest.approx(0.05)

    def completed_status():
        """Return telemetry once pulse time expires without a lifecycle fault."""
        status = client.status()
        return (
            status
            if status["state"] == "ARMED_MANUAL" and status["requested_bridge"] == "0"
            else None
        )

    completed = _wait_until(completed_status)
    assert completed["faults"] == "0"
    assert float(completed["applied_duty"]) == 0.0
    client.stop()
    _wait_until(lambda: client.status()["state"] == "DISARMED")


def test_arm_excitation_dry_run_traverses_return_and_hold(tmp_path):
    """Exercise native excitation phases through scheduling, IPC, and leases."""
    socket_path = pathlib.Path("/tmp") / (
        f"pidp-excitation-{os.getpid()}-{uuid.uuid4().hex[:8]}.sock"
    )
    process = subprocess.Popen(
        [
            RUNTIME_BINARY,
            "--ticks",
            "100000",
            "--lock",
            str(tmp_path / "excitation.lock"),
            "--socket",
            str(socket_path),
            "--controller",
            "arm-excitation",
            "--log",
            str(tmp_path / "excitation.jsonl"),
        ],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    _wait_until(lambda: socket_path.exists() or process.poll() is not None)
    if process.poll() is not None:
        raise AssertionError(process.stderr.read())
    client = BlueSupervisorClient(socket_path)
    try:
        client.configure()
        _wait_until(lambda: client.status()["configured"] == "1")
        client.start(1)
        phases = set()
        peak_target = 0.0
        peak_duty = 0.0
        renewal = 1
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            status = client.status()
            phases.add(int(status["controller_phase"]))
            peak_target = max(
                peak_target, abs(float(status["target_arm_position_rad"]))
            )
            peak_duty = max(peak_duty, abs(float(status["requested_duty"])))
            if status["recipe_complete"] == "1":
                break
            client.renew(1, renewal)
            renewal += 1
            time.sleep(0.02)
        terminal = client.status()
        assert phases.issuperset({0, 1, 2})
        assert peak_target > 0.25
        assert 0.0 < peak_duty <= 0.15
        assert terminal["recipe_complete"] == "1"
        assert terminal["recipe_aborted"] == "0"
        assert terminal["faults"] == "0"
        assert float(terminal["target_arm_position_rad"]) == pytest.approx(0.0)
        client.stop()
        _wait_until(lambda: client.status()["state"] == "DISARMED")
        client.shutdown()
        assert process.wait(timeout=2.0) == 0
        records = [
            json.loads(line)
            for line in (tmp_path / "excitation.jsonl").read_text().splitlines()
        ]
        telemetry = [record for record in records if record["type"] == "telemetry"]
        assert records[-1] == {"type": "summary", "dropped_records": 0}
        assert {record["controller_phase"] for record in telemetry}.issuperset(
            {0, 1, 2}
        )
        assert (
            max(abs(record["target_arm_position_rad"]) for record in telemetry) > 0.25
        )
        assert any(record["recipe_complete"] == 1 for record in telemetry)
    finally:
        if process.poll() is None:
            process.terminate()
            process.wait(timeout=2.0)
        try:
            socket_path.unlink()
        except FileNotFoundError:
            pass


def test_second_daemon_cannot_acquire_backend_ownership(dry_runtime):
    """Require a second process sharing the owner lock to fail before serving IPC."""
    first, _first_socket, lock_path = dry_runtime
    second_socket = pathlib.Path("/tmp") / (
        f"pidp-runtime-second-{os.getpid()}-{uuid.uuid4().hex[:8]}.sock"
    )
    second = subprocess.run(
        [
            RUNTIME_BINARY,
            "--ticks",
            "10",
            "--lock",
            str(lock_path),
            "--socket",
            str(second_socket),
        ],
        capture_output=True,
        text=True,
        timeout=2.0,
        check=False,
    )
    assert second.returncode != 0
    assert "owner lock unavailable" in second.stderr
    assert first.poll() is None
    assert not second_socket.exists()
