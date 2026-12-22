"""Plan and execute the contiguous detached-arm Blue identification run.

The Python process never drives M1 directly.  It starts the native one-shot
daemon once per planned pulse, supplies an exact generated recipe, renews the
short supervisor lease while the pulse runs, waits for measured mechanical
settling, and shuts that daemon down before advancing.  Any invalid sample,
fault, voltage excursion, aborted recipe, timeout, or child-process failure
terminates the entire experiment rather than skipping a condition.
"""

import argparse
import collections
import dataclasses
import json
import os
import random
import subprocess
import time
from pathlib import Path

import yaml

from pidpendulum.blue_supervisor import BlueSupervisorClient, SupervisorProtocolError


@dataclasses.dataclass(frozen=True)
class Condition:
    """One unsigned duty/duration pair; planning adds both command signs."""

    condition_id: str
    duty: float
    duration_ms: int


@dataclasses.dataclass(frozen=True)
class Pulse:
    """One signed one-shot in its reproducible block and sequence position."""

    block: int
    index: int
    condition: Condition
    sign: int

    @property
    def duty(self):
        """Return controller-facing signed duty after polarity calibration."""
        return self.sign * self.condition.duty

    @property
    def recipe_id(self):
        """Return the exact ID independently allowlisted by native code."""
        direction = "positive" if self.sign > 0 else "negative"
        return f"m1-sysid-{self.condition.condition_id}-{direction}-v1"


@dataclasses.dataclass(frozen=True)
class Experiment:
    """Validated immutable settings used by planning and runtime checks."""

    experiment_id: str
    random_seed: int
    repetitions: int
    minimum_settle_s: float
    settled_window_s: float
    maximum_settle_s: float
    block_pause_s: float
    encoder_settle_counts: int
    maximum_settled_speed_rad_s: float
    minimum_battery_voltage_v: float
    maximum_battery_voltage_v: float
    conditions: tuple


# Duplicating the reviewed matrix here is intentional: the experiment YAML may
# select it, but cannot silently add pulse energy without code and test changes.
EXPECTED_CONDITIONS = {
    ("d125-t250", 0.125, 250),
    ("d150-t250", 0.15, 250),
    ("d200-t100", 0.20, 100),
    ("d200-t250", 0.20, 250),
    ("d200-t500", 0.20, 500),
    ("d250-t250", 0.25, 250),
    ("d250-t500", 0.25, 500),
    ("d350-t100", 0.35, 100),
    ("d350-t250", 0.35, 250),
    ("d500-t050", 0.50, 50),
    ("d500-t100", 0.50, 100),
    ("d750-t025", 0.75, 25),
    ("d750-t050", 0.75, 50),
}


def load_experiment(path):
    """Load the exact v1 experiment and reject authority-expanding edits."""
    document = yaml.safe_load(Path(path).read_text())
    conditions = tuple(Condition(**item) for item in document["conditions"])
    observed = {(item.condition_id, item.duty, item.duration_ms) for item in conditions}
    fixed = {
        "schema_version": 1,
        "experiment_id": "detached-arm-system-id-v1",
        "repetitions": 5,
        "minimum_settle_s": 5.0,
        "settled_window_s": 1.0,
        "maximum_settle_s": 20.0,
        "block_pause_s": 10.0,
        "encoder_settle_counts": 2,
        "maximum_settled_speed_rad_s": 0.05,
        "minimum_battery_voltage_v": 6.5,
        "maximum_battery_voltage_v": 8.5,
    }
    if any(document.get(key) != value for key, value in fixed.items()):
        raise ValueError(
            "experiment timing, bounds, or identity differ from reviewed v1"
        )
    if observed != EXPECTED_CONDITIONS or len(conditions) != len(observed):
        raise ValueError("condition matrix differs from reviewed v1")
    return Experiment(
        experiment_id=document["experiment_id"],
        random_seed=int(document["random_seed"]),
        repetitions=document["repetitions"],
        minimum_settle_s=document["minimum_settle_s"],
        settled_window_s=document["settled_window_s"],
        maximum_settle_s=document["maximum_settle_s"],
        block_pause_s=document["block_pause_s"],
        encoder_settle_counts=document["encoder_settle_counts"],
        maximum_settled_speed_rad_s=document["maximum_settled_speed_rad_s"],
        minimum_battery_voltage_v=document["minimum_battery_voltage_v"],
        maximum_battery_voltage_v=document["maximum_battery_voltage_v"],
        conditions=conditions,
    )


def build_plan(experiment):
    """Build five balanced blocks with paired signs and recorded randomization.

    Block one orders condition pairs by increasing duty and then duration for
    progressive peak-authority qualification. Later blocks shuffle pair order. Every block
    independently randomizes which sign occurs first within each adjacent pair.
    """
    generator = random.Random(experiment.random_seed)
    pulses = []
    next_index = 1
    for block in range(1, experiment.repetitions + 1):
        conditions = list(experiment.conditions)
        if block == 1:
            conditions.sort(key=lambda item: (item.duty, item.duration_ms))
        else:
            generator.shuffle(conditions)
        for condition in conditions:
            signs = [1, -1]
            generator.shuffle(signs)
            for sign in signs:
                pulses.append(Pulse(block, next_index, condition, sign))
                next_index += 1
    return tuple(pulses)


def write_recipe(path, pulse, experiment):
    """Write the complete flat native recipe corresponding to one plan entry."""
    recipe = {
        "schema_version": 1,
        "recipe_id": pulse.recipe_id,
        "motor_channel": 1,
        "duty": pulse.duty,
        "duration_ms": pulse.condition.duration_ms,
        "maximum_duty": pulse.condition.duty,
        "maximum_duty_slew_per_s": 200.0 * pulse.condition.duty,
        "maximum_abs_arm_speed_rad_s": 12.0,
        "minimum_battery_voltage_v": experiment.minimum_battery_voltage_v,
        "maximum_battery_voltage_v": experiment.maximum_battery_voltage_v,
        "terminal_bridge_mode": "standby",
        "cooldown_ms": 5000,
    }
    # Debian Buster supplies PyYAML 3.13, which predates the ``sort_keys``
    # option. Native parsing is key-based, so emitted mapping order is irrelevant.
    Path(path).write_text(yaml.safe_dump(recipe, default_flow_style=False))


def _numeric_status(status):
    """Convert only runtime fields needed for fail-closed experiment checks."""
    return {
        "faults": int(status["faults"]),
        "raw_validity": int(status["raw_validity"]),
        "arm_count": int(status["arm_count"]),
        "arm_velocity_rad_s": float(status["arm_velocity_rad_s"]),
        "battery_v": float(status["battery_v"]),
        "complete": int(status["recipe_complete"]),
        "aborted": int(status["recipe_aborted"]),
    }


def _check_status(status, experiment, require_battery=True):
    """Reject faults, incomplete sensors, or an out-of-range energized bus."""
    values = _numeric_status(status)
    if values["faults"] != 0 or values["raw_validity"] != 7:
        raise RuntimeError(f"unsafe native status: {status}")
    if require_battery and not (
        experiment.minimum_battery_voltage_v
        <= values["battery_v"]
        <= experiment.maximum_battery_voltage_v
    ):
        raise RuntimeError(f"battery outside experiment bounds: {values['battery_v']}")
    return values


def _wait_for_socket(path, process, timeout_s=10.0):
    """Wait for daemon IPC readiness while also detecting early child failure."""
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if Path(path).exists():
            return
        if process.poll() is not None:
            raise RuntimeError("native daemon exited before IPC readiness")
        time.sleep(0.05)
    raise RuntimeError("native daemon IPC readiness timeout")


def _wait_for_completion(client, experiment, pulse):
    """Renew authority and return the first completed pulse status."""
    deadline = time.monotonic() + pulse.condition.duration_ms / 1000.0 + 3.0
    renewal_sequence = 1
    next_renewal = time.monotonic() + 0.1
    while time.monotonic() < deadline:
        status = client.status()
        values = _check_status(status, experiment)
        if values["aborted"]:
            raise RuntimeError(f"recipe aborted: {status}")
        if values["complete"]:
            return status
        if time.monotonic() >= next_renewal:
            client.renew(1, renewal_sequence)
            renewal_sequence += 1
            next_renewal += 0.1
        time.sleep(0.02)
    raise RuntimeError("pulse completion timeout")


def _wait_until_settled(client, experiment, minimum_wait_s):
    """Require both elapsed pause and a full quiet encoder/speed window."""
    start = time.monotonic()
    samples = collections.deque()
    while time.monotonic() - start <= experiment.maximum_settle_s:
        now = time.monotonic()
        status = client.status()
        values = _check_status(status, experiment)
        samples.append((now, values["arm_count"], abs(values["arm_velocity_rad_s"])))
        while samples and now - samples[0][0] > experiment.settled_window_s:
            samples.popleft()
        elapsed = now - start
        window_full = (
            samples and now - samples[0][0] >= 0.9 * experiment.settled_window_s
        )
        counts = [sample[1] for sample in samples]
        speeds = [sample[2] for sample in samples]
        if (
            elapsed >= minimum_wait_s
            and window_full
            and max(counts) - min(counts) <= experiment.encoder_settle_counts
            and max(speeds) <= experiment.maximum_settled_speed_rad_s
        ):
            return status
        time.sleep(0.1)
    raise RuntimeError("arm did not satisfy the settling criterion")


def _write_progress(path, experiment, plan, completed):
    """Atomically preserve the plan and every completed terminal observation."""
    payload = {
        "schema_version": 1,
        "experiment_id": experiment.experiment_id,
        "random_seed": experiment.random_seed,
        "plan": [
            {
                **dataclasses.asdict(item),
                "duty": item.duty,
                "recipe_id": item.recipe_id,
            }
            for item in plan
        ],
        "completed": completed,
    }
    temporary = Path(str(path) + ".tmp")
    temporary.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n")
    temporary.replace(path)


def run_experiment(experiment, plan, executable, runtime_config, output_directory):
    """Execute the complete plan on Blue, stopping on the first anomaly."""
    if os.geteuid() != 0:
        raise PermissionError("hardware execution must run as root")
    output_directory = Path(output_directory)
    output_directory.mkdir(parents=True, exist_ok=False)
    recipes = output_directory / "recipes"
    logs = output_directory / "native"
    recipes.mkdir()
    logs.mkdir()
    progress_path = output_directory / "progress.json"
    socket_path = "/tmp/pidpendulum-system-id.sock"
    lock_path = "/tmp/pidpendulum-system-id.lock"
    completed = []
    _write_progress(progress_path, experiment, plan, completed)
    print(f"PLAN_READY pulses={len(plan)} seed={experiment.random_seed}", flush=True)
    time.sleep(10.0)

    for offset, pulse in enumerate(plan):
        stem = f"{pulse.index:03d}-{pulse.recipe_id}"
        recipe_path = recipes / f"{stem}.yaml"
        native_log = logs / f"{stem}.jsonl"
        daemon_log = logs / f"{stem}.daemon.txt"
        write_recipe(recipe_path, pulse, experiment)
        command = [
            str(executable),
            "--runtime-config",
            str(runtime_config),
            "--recipe",
            str(recipe_path),
            "--i-confirm-attended-connected-test-without-independent-watchdog",
            "--log",
            str(native_log),
            "--lock",
            lock_path,
            "--socket",
            socket_path,
        ]
        process = None
        client = None
        with daemon_log.open("w") as daemon_stream:
            try:
                process = subprocess.Popen(
                    command, stdout=daemon_stream, stderr=subprocess.STDOUT, text=True
                )
                _wait_for_socket(socket_path, process)
                client = BlueSupervisorClient(socket_path)
                client.configure()
                pre_status = client.status()
                _check_status(pre_status, experiment)
                print(
                    f"PULSE {pulse.index}/{len(plan)} block={pulse.block} "
                    f"duty={pulse.duty:+.3f} duration_ms={pulse.condition.duration_ms} "
                    f"battery_v={float(pre_status['battery_v']):.3f}",
                    flush=True,
                )
                client.start(1)
                terminal = _wait_for_completion(client, experiment, pulse)
                last_in_block = (
                    offset + 1 == len(plan) or plan[offset + 1].block != pulse.block
                )
                pause = (
                    max(experiment.minimum_settle_s, experiment.block_pause_s)
                    if last_in_block
                    else experiment.minimum_settle_s
                )
                settled = _wait_until_settled(client, experiment, pause)
                client.shutdown()
                process.wait(timeout=10.0)
                if process.returncode != 0:
                    raise RuntimeError(
                        f"native daemon failed with {process.returncode}"
                    )
                completed.append(
                    {
                        "index": pulse.index,
                        "recipe_id": pulse.recipe_id,
                        "pre_status": pre_status,
                        "terminal_status": terminal,
                        "settled_status": settled,
                    }
                )
                _write_progress(progress_path, experiment, plan, completed)
            except BaseException:
                if client is not None:
                    try:
                        client.shutdown()
                    except (OSError, SupervisorProtocolError):
                        # Preserve the original experiment failure; the native
                        # process is terminated below if IPC cleanup also fails.
                        print("WARNING supervisor shutdown failed", flush=True)
                if process is not None and process.poll() is None:
                    process.terminate()
                    process.wait(timeout=10.0)
                raise
    print(f"EXPERIMENT_COMPLETE pulses={len(completed)}", flush=True)


def main(argv=None):
    """Create a plan on any host or execute it explicitly on Blue."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--experiment", type=Path, required=True)
    parser.add_argument("--plan-output", type=Path)
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--executable", type=Path)
    parser.add_argument("--runtime-config", type=Path)
    parser.add_argument("--output", type=Path)
    arguments = parser.parse_args(argv)
    experiment = load_experiment(arguments.experiment)
    plan = build_plan(experiment)
    if arguments.plan_output:
        _write_progress(arguments.plan_output, experiment, plan, [])
    if arguments.execute:
        if not all((arguments.executable, arguments.runtime_config, arguments.output)):
            parser.error(
                "--execute requires --executable, --runtime-config, and --output"
            )
        run_experiment(
            experiment,
            plan,
            arguments.executable,
            arguments.runtime_config,
            arguments.output,
        )
    else:
        print(f"PLAN_OK pulses={len(plan)} seed={experiment.random_seed}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
