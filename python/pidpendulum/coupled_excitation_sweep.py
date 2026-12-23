"""Run the fixed staged coupled-excitation sweep on BeagleBone Blue.

The native executable owns all 200 Hz control and safety decisions. This
non-real-time runner only sequences separately bounded trials, renews leases,
checks stationary admission, and preserves an auditable deterministic plan.
"""

import argparse
import json
import random
import subprocess
import time
from pathlib import Path

from pidpendulum.blue_supervisor import BlueSupervisorClient, SupervisorProtocolError

PROFILES = ("pos2p5", "neg2p5", "pos3", "neg3", "pos4", "neg4", "pos5", "neg5")


def build_plan(seed=4087):
    """Build one ascending qualification ladder then two randomized blocks."""
    qualification = list(PROFILES)
    generator = random.Random(seed)
    plan = []
    for order, profile in enumerate(qualification, start=1):
        plan.append({"trial": order, "block": 0, "profile": profile})
    for block in (1, 2):
        profiles = list(PROFILES)
        generator.shuffle(profiles)
        for profile in profiles:
            plan.append({"trial": len(plan) + 1, "block": block, "profile": profile})
    return plan


def settling_window_is_valid(samples):
    """Require stationary arm, quiet downward pendulum, and valid battery."""
    if len(samples) < 10:
        return False
    arm_counts = [sample["arm_count"] for sample in samples]
    pendulum = [sample["pendulum_adc"] for sample in samples]
    batteries = [sample["battery_v"] for sample in samples]
    return (
        max(arm_counts) - min(arm_counts) <= 2
        and min(pendulum) >= 3800
        and max(pendulum) <= 4095
        and max(pendulum) - min(pendulum) <= 25
        and min(batteries) >= 6.5
        and max(batteries) <= 8.5
    )


def wait_for_socket(path, process, timeout_s=5.0):
    """Wait for native IPC readiness while detecting startup failure."""
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if path.exists():
            return
        if process.poll() is not None:
            raise RuntimeError("native trial exited before IPC became ready")
        time.sleep(0.01)
    raise RuntimeError("native trial IPC socket did not appear")


def observe_settled(sensor_executable, runtime_config, stem, minimum_wait_s):
    """Use the motor-disabled sensor daemon for the settling admission window."""
    time.sleep(minimum_wait_s)
    socket_path = Path("/tmp") / f"pidpendulum-{stem}-settle.sock"
    lock_path = Path("/tmp") / f"pidpendulum-{stem}-settle.lock"
    process = subprocess.Popen(
        [
            str(sensor_executable),
            "--config",
            str(runtime_config),
            "--lock",
            str(lock_path),
            "--socket",
            str(socket_path),
            "--deadline-tolerance-ms",
            "100",
        ]
    )
    samples = []
    try:
        wait_for_socket(socket_path, process)
        client = BlueSupervisorClient(socket_path)
        client.configure()
        client.start(1)
        sequence = 1
        start = time.monotonic()
        while time.monotonic() - start <= 1.1:
            time.sleep(0.05)
            client.renew(1, sequence)
            sequence += 1
            status = client.status()
            now = time.monotonic()
            if int(status["raw_sequence"]) <= 0:
                continue
            samples.append(
                {
                    "time": now,
                    "arm_count": int(status["arm_count"]),
                    "arm_velocity_rad_s": float(status["arm_velocity_rad_s"]),
                    "pendulum_adc": int(status["pendulum_adc"]),
                    "battery_v": float(status["battery_v"]),
                }
            )
        client.shutdown()
        process.wait(timeout=5.0)
        if not settling_window_is_valid(samples):
            raise RuntimeError("mechanism did not satisfy compound-sweep settling gate")
    finally:
        if process.poll() is None:
            process.terminate()
            process.wait(timeout=5.0)
        for transient_path in (socket_path, lock_path):
            try:
                transient_path.unlink()
            except FileNotFoundError:
                pass


def qualify_log(path):
    """Reject incomplete, faulted, aborted, or dropped native evidence."""
    records = [json.loads(line) for line in path.read_text().splitlines() if line]
    telemetry = [record for record in records if record.get("type") == "telemetry"]
    if not telemetry or records[-1] != {"type": "summary", "dropped_records": 0}:
        raise RuntimeError("trial log is incomplete or dropped records")
    if any(record.get("faults", 0) for record in telemetry):
        raise RuntimeError("trial log contains a runtime fault")
    if any(record.get("recipe_aborted", 0) for record in telemetry):
        raise RuntimeError("trial controller aborted")
    if not any(record.get("recipe_complete", 0) for record in telemetry):
        raise RuntimeError("trial did not reach HOLD")


def run_trial(
    entry,
    executable,
    sensor_executable,
    runtime_config,
    output_directory,
    first_trial,
):
    """Run one independently bounded native daemon from settle through exit."""
    stem = f"trial-{entry['trial']:02d}-{entry['profile']}"
    socket_path = Path("/tmp") / f"pidpendulum-{stem}.sock"
    lock_path = Path("/tmp") / f"pidpendulum-{stem}.lock"
    log_path = output_directory / f"{stem}.jsonl"
    observe_settled(
        sensor_executable,
        runtime_config,
        stem,
        minimum_wait_s=1.0 if first_trial else 10.0,
    )
    command = [
        str(executable),
        "--config",
        str(runtime_config),
        "--lock",
        str(lock_path),
        "--socket",
        str(socket_path),
        "--log",
        str(log_path),
        "--deadline-tolerance-ms",
        "100",
        "--excitation-profile",
        entry["profile"],
    ]
    process = subprocess.Popen(command)
    try:
        wait_for_socket(socket_path, process)
        client = BlueSupervisorClient(socket_path)
        client.configure()
        time.sleep(0.05)
        client.start(1)
        sequence = 1
        while process.poll() is None:
            time.sleep(0.04)
            try:
                client.renew(1, sequence)
                sequence += 1
            except (OSError, SupervisorProtocolError):
                break
        return_code = process.wait(timeout=5.0)
        if return_code != 0:
            raise RuntimeError(f"native trial exited with status {return_code}")
        qualify_log(log_path)
    finally:
        if process.poll() is None:
            process.terminate()
            process.wait(timeout=5.0)
        for transient_path in (socket_path, lock_path):
            try:
                transient_path.unlink()
            except FileNotFoundError:
                pass


def main(argv=None):
    """Write a deterministic plan or execute it serially on the Blue."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--executable", type=Path, required=True)
    parser.add_argument("--runtime-config", type=Path, required=True)
    parser.add_argument("--sensor-executable", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--seed", type=int, default=4087)
    parser.add_argument("--execute", action="store_true")
    arguments = parser.parse_args(argv)
    plan = build_plan(arguments.seed)
    arguments.output.mkdir(parents=True, exist_ok=True)
    (arguments.output / "plan.json").write_text(
        json.dumps(
            {"schema_version": 1, "seed": arguments.seed, "trials": plan}, indent=2
        )
        + "\n"
    )
    if not arguments.execute:
        print(f"PLAN_OK trials={len(plan)} seed={arguments.seed}")
        return 0
    for index, entry in enumerate(plan):
        print(
            f"TRIAL_START trial={entry['trial']} block={entry['block']} "
            f"profile={entry['profile']}",
            flush=True,
        )
        run_trial(
            entry,
            arguments.executable,
            arguments.sensor_executable,
            arguments.runtime_config,
            arguments.output,
            first_trial=index == 0,
        )
        print(f"TRIAL_OK trial={entry['trial']}", flush=True)
    print(f"EXPERIMENT_OK trials={len(plan)}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
