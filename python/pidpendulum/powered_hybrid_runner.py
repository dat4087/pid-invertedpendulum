"""Run one bounded native hybrid qualification lifecycle on BeagleBone Blue.

This module runs on the Blue beside the native daemon. Keeping lease renewal
local avoids making motor authority depend on SSH latency. The native runtime
still owns every real-time decision, the 3,000-sample (15 control-second)
deadline, output limits, and fault response; this runner can only configure,
start, renew, stop, and request shutdown through the bounded PDP/1 protocol.

``maximum_run_s`` is intentionally only a coarse wall-clock failsafe. Process
startup, IPC service, logging, and a non-realtime Linux clock made a 15-second
host deadline truncate one physical run after only 450 armed control samples.
The wall guard must therefore exceed the native control-sample deadline; it
does not extend motor authority because the native daemon independently stops
after 3,000 armed releases.
"""

from __future__ import annotations

import argparse
import json
import math
import subprocess
import time
from pathlib import Path

from pidpendulum.blue_supervisor import BlueSupervisorClient, SupervisorProtocolError

DISARMED_STATE = "DISARMED"
ARMED_STATE = "ARMED_MANUAL"


def wait_for_socket(path, process, timeout_s=5.0):
    """Wait for native IPC readiness while detecting an early daemon exit."""
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if path.exists():
            return
        if process.poll() is not None:
            raise RuntimeError("native hybrid daemon exited before IPC readiness")
        time.sleep(0.01)
    raise RuntimeError("native hybrid daemon IPC readiness timeout")


def wait_for_state(client, expected, timeout_s=1.0):
    """Return telemetry after the control thread publishes ``expected`` state."""
    deadline = time.monotonic() + timeout_s
    latest = None
    while time.monotonic() < deadline:
        latest = client.status()
        if latest["state"] == expected:
            return latest
        time.sleep(0.01)
    raise RuntimeError(f"native state did not become {expected}: {latest}")


def summarize_log(path, expected_recipe="powered-hybrid-effective-v2"):
    """Validate a complete log and return concise powered-run measurements."""
    records = [
        json.loads(line)
        for line in path.read_text(encoding="utf-8").splitlines()
        if line.strip()
    ]
    if not records or records[0].get("type") != "metadata":
        raise RuntimeError("powered run log has no metadata")
    if records[0].get("recipe_id") != expected_recipe:
        raise RuntimeError("powered run log has an unexpected recipe")
    if records[-1] != {"type": "summary", "dropped_records": 0}:
        raise RuntimeError("powered run log is incomplete or dropped records")
    armed = [
        record
        for record in records
        if record.get("type") == "telemetry"
        and record.get("runtime_state") == 2
        and record.get("raw_sequence", 0) > 0
    ]
    if not armed:
        return {"armed_samples": 0, "faults": 0, "peak_duty": 0.0}
    required_raw_validity = 0x01 | 0x02  # E1 arm encoder and AI0 pendulum ADC.
    if any(
        int(record.get("raw_validity", 0)) & required_raw_validity
        != required_raw_validity
        for record in armed
    ):
        raise RuntimeError(
            "powered run lacked required physical sensor validity; "
            "refusing to report a no-I/O trace as hardware evidence"
        )
    return {
        "armed_samples": len(armed),
        "faults": max(int(record["faults"]) for record in armed),
        "peak_duty": max(abs(float(record["applied_duty"])) for record in armed),
        "peak_arm_rate_rad_s": max(
            abs(float(record["arm_velocity_rad_s"])) for record in armed
        ),
        "peak_pendulum_rate_rad_s": max(
            abs(float(record["pendulum_velocity_rad_s"])) for record in armed
        ),
        "minimum_battery_v": min(float(record["battery_v"]) for record in armed),
        "maximum_battery_v": max(float(record["battery_v"]) for record in armed),
    }


def run(arguments):
    """Run a disarmed smoke lifecycle or one explicitly requested powered run."""
    stem = f"pidpendulum-powered-{int(time.time())}"
    socket_path = Path("/tmp") / f"{stem}.sock"
    lock_path = Path("/tmp") / f"{stem}.lock"
    command = [
        str(arguments.executable),
        "--config",
        str(arguments.runtime_config),
        "--lock",
        str(lock_path),
        "--socket",
        str(socket_path),
        "--log",
        str(arguments.output),
    ]
    if arguments.capture_identification:
        command.append("--capture-identification")
    if arguments.capture_identification_qualification:
        command.append("--capture-identification-qualification")
        command.extend(
            [
                "--capture-identification-direction",
                arguments.capture_identification_direction,
            ]
        )
        command.extend(
            [
                "--capture-identification-energy-scale",
                str(arguments.capture_identification_energy_scale),
            ]
        )
    process = subprocess.Popen(command)
    client = None
    try:
        wait_for_socket(socket_path, process)
        client = BlueSupervisorClient(socket_path, timeout_s=2.0)
        client.configure()
        wait_for_state(client, DISARMED_STATE)
        if not arguments.execute:
            client.shutdown()
            process.wait(timeout=5.0)
            summary = summarize_log(arguments.output, arguments.expected_recipe)
            print(f"SMOKE_OK armed_samples={summary['armed_samples']}", flush=True)
            return 0

        print(f"POWERED_COUNTDOWN seconds={arguments.countdown_s:.1f}", flush=True)
        time.sleep(arguments.countdown_s)
        client.start(1)
        wait_for_state(client, ARMED_STATE)
        renewal_sequence = 1
        # The Blue image has exhibited a variable ratio between Python's
        # monotonic clock and the native scheduler's raw clock. A wall deadline
        # therefore truncated nominal 3,000-release runs after anywhere from
        # 450 to 1,970 releases. Bound supervision by renewal transactions
        # instead; the native daemon remains the authority for the exact 3,000
        # armed-release deadline and exits independently of this client.
        # Budget one transaction per nominal 5 ms control period. In normal
        # operation the native 3,000-release deadline exits first; 15,000
        # transactions for the 75-second guard merely bound a distorted-clock
        # or stalled-control fallback without relying on Python elapsed time.
        maximum_renewals = math.ceil(arguments.maximum_run_s / 0.005)
        daemon_disconnected = False
        termination_reason = "renewal_limit"
        completed_renewals = 0
        final_status = None
        for _ in range(maximum_renewals):
            if process.poll() is not None:
                termination_reason = "native_exit"
                break
            # Renew before requesting telemetry so an unusually slow STATUS
            # response cannot consume the remaining lease margin.
            try:
                client.renew(1, renewal_sequence)
                renewal_sequence += 1
                status = client.status()
                completed_renewals += 1
                final_status = status
            except (OSError, SupervisorProtocolError):
                # A native fault or armed deadline closes IPC as part of its
                # orderly safe exit. Defer interpretation to the durable log
                # instead of obscuring that result with a client traceback.
                daemon_disconnected = True
                termination_reason = "ipc_disconnect"
                break
            if status["state"] != ARMED_STATE:
                termination_reason = f"state_{status['state']}"
                break
            time.sleep(0.04)
        if daemon_disconnected:
            process.wait(timeout=5.0)
        elif process.poll() is None:
            client.stop()
            wait_for_state(client, DISARMED_STATE)
            client.shutdown()
        process.wait(timeout=5.0)
        summary = summarize_log(arguments.output, arguments.expected_recipe)
        print(
            "POWERED_COMPLETE "
            + " ".join(f"{key}={value}" for key, value in summary.items()),
            flush=True,
        )
        print(
            "POWERED_RUNNER_STOP "
            f"reason={termination_reason} renewals={completed_renewals} "
            f"control_sequence={final_status.get('control_sequence', 'none') if final_status else 'none'}",
            flush=True,
        )
        return 0
    finally:
        if process.poll() is None:
            # First revoke authority through the protocol. If IPC itself has
            # failed, wait beyond the lease before terminating the daemon so
            # native expiry—not a process signal—is the primary safe action.
            if client is not None:
                try:
                    client.stop()
                except (OSError, SupervisorProtocolError):
                    pass
            time.sleep(0.6)
            try:
                if client is not None:
                    client.shutdown()
            except (OSError, SupervisorProtocolError):
                pass
            try:
                process.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                process.terminate()
                process.wait(timeout=5.0)
        for transient in (socket_path, lock_path):
            try:
                transient.unlink()
            except FileNotFoundError:
                pass


def main(argv=None):
    """Parse the fixed-envelope runner interface and execute one lifecycle."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--executable", type=Path, required=True)
    parser.add_argument("--runtime-config", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--countdown-s", type=float, default=3.0)
    parser.add_argument("--maximum-run-s", type=float, default=15.0)
    parser.add_argument("--capture-identification", action="store_true")
    parser.add_argument(
        "--capture-identification-qualification",
        action="store_true",
        help="run only the first qualified identification condition",
    )
    parser.add_argument(
        "--capture-identification-direction",
        choices=("negative", "positive"),
        default="negative",
    )
    parser.add_argument(
        "--capture-identification-energy-scale", type=float, default=1.04
    )
    parser.add_argument("--expected-recipe", default="powered-hybrid-effective-v2")
    arguments = parser.parse_args(argv)
    if arguments.countdown_s < 0.0 or arguments.countdown_s > 10.0:
        parser.error("countdown must be between zero and ten seconds")
    if arguments.maximum_run_s < 15.0 or arguments.maximum_run_s > 90.0:
        parser.error("maximum run wall guard must be in [15, 90] seconds")
    arguments.output.parent.mkdir(parents=True, exist_ok=True)
    return run(arguments)


if __name__ == "__main__":  # pragma: no cover - exercised through Pixi/Blue
    raise SystemExit(main())
