"""Plan and execute contiguous Blue mechanism-identification runs.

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
import socket
import subprocess
import time
from pathlib import Path

import yaml

from pidpendulum.blue_supervisor import BlueSupervisorClient, SupervisorProtocolError


@dataclasses.dataclass(frozen=True)
class Condition:
    """One unsigned DRIVE plateau followed by its native terminal phase.

    Legacy pulse matrices leave ``terminal_duration_ms`` at zero and therefore
    complete immediately after DRIVE.  The steady-state/decay matrix supplies
    a nonzero duration so native code, rather than Python timing, owns the full
    COAST or BRAKE observation interval.
    """

    condition_id: str
    duty: float
    duration_ms: int
    terminal_bridge_mode: str = "standby"
    terminal_duration_ms: int = 0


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
        if self.condition.terminal_duration_ms:
            return f"m1-decay-{self.condition.condition_id}-{direction}-v1"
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
    maximum_pulse_speed_rad_s: float
    minimum_battery_voltage_v: float
    maximum_battery_voltage_v: float
    conditions: tuple
    mechanism_configuration: str
    pendulum_down_min_count: object = None
    pendulum_down_max_count: object = None
    pendulum_settle_counts: object = None


# Duplicating the reviewed matrix here is intentional: the experiment YAML may
# select it, but cannot silently add pulse energy without code and test changes.
SYSTEM_ID_CONDITIONS = {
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

# This lower-authority matrix resolves the breakaway transition much more
# finely than the broad system-identification sweep. Lower-duty pulses retain
# 400 ms for breakaway observation; observed acceleration sets shorter windows
# above 11% so the 1 rad/s native limit remains meaningful.
BREAKAWAY_CONDITIONS = {
    ("d080-t400", 0.08, 400),
    ("d090-t400", 0.09, 400),
    ("d100-t400", 0.10, 400),
    ("d110-t400", 0.11, 400),
    ("d120-t150", 0.12, 150),
    ("d130-t125", 0.13, 125),
    ("d150-t100", 0.15, 100),
}

# Six plateaus are each followed by both electrical decay modes. Five seconds
# is long relative to the fitted 3.68/s powered velocity time constant, while
# ten seconds retains the slow mechanical tail without relying on IPC timing.
STEADY_DECAY_CONDITIONS = {
    (f"d{round(1000 * duty):03d}-t5000-{mode}", duty, 5000, mode, 10_000)
    for duty in (0.15, 0.20, 0.30, 0.40, 0.50, 0.65)
    for mode in ("coast", "brake")
}


def load_experiment(path):
    """Load one reviewed v1 experiment and reject authority-expanding edits."""
    document = yaml.safe_load(Path(path).read_text())
    conditions = tuple(Condition(**item) for item in document["conditions"])
    observed = {
        (
            item.condition_id,
            item.duty,
            item.duration_ms,
            item.terminal_bridge_mode,
            item.terminal_duration_ms,
        )
        for item in conditions
    }
    common = {
        "schema_version": 1,
        "minimum_settle_s": 5.0,
        "settled_window_s": 1.0,
        "maximum_settle_s": 20.0,
        "block_pause_s": 10.0,
        "encoder_settle_counts": 2,
        "maximum_settled_speed_rad_s": 0.05,
        "minimum_battery_voltage_v": 6.5,
        "maximum_battery_voltage_v": 8.5,
    }
    if any(document.get(key) != value for key, value in common.items()):
        raise ValueError(
            "experiment timing, bounds, or identity differ from reviewed v1"
        )
    identities = {
        "detached-arm-system-id-v1": (
            "pendulum_detached",
            5,
            12.0,
            SYSTEM_ID_CONDITIONS,
        ),
        "attached-pendulum-system-id-v1": (
            "pendulum_attached",
            5,
            12.0,
            SYSTEM_ID_CONDITIONS,
        ),
        "detached-arm-breakaway-v1": (
            "pendulum_detached",
            3,
            4.0,
            BREAKAWAY_CONDITIONS,
        ),
        "detached-arm-steady-decay-v1": (
            "pendulum_detached",
            3,
            70.0,
            STEADY_DECAY_CONDITIONS,
        ),
    }
    identity = identities.get(document.get("experiment_id"))
    if identity is None:
        raise ValueError("unknown experiment identity")
    expected_configuration, repetitions, pulse_speed, expected_conditions = identity
    expected_conditions = {
        item if len(item) == 5 else (*item, "standby", 0)
        for item in expected_conditions
    }
    if document.get("repetitions") != repetitions:
        raise ValueError("repetition count differs from reviewed v1")
    if document.get("maximum_pulse_speed_rad_s", pulse_speed) != pulse_speed:
        raise ValueError("pulse speed bound differs from reviewed v1")
    if observed != expected_conditions or len(conditions) != len(observed):
        raise ValueError("condition matrix differs from reviewed v1")
    if document.get("mechanism_configuration") != expected_configuration:
        raise ValueError("experiment identity and mechanism configuration disagree")
    pendulum_keys = (
        "pendulum_down_min_count",
        "pendulum_down_max_count",
        "pendulum_settle_counts",
    )
    if expected_configuration == "pendulum_attached":
        if tuple(document.get(key) for key in pendulum_keys) != (3925, 3975, 20):
            raise ValueError("attached pendulum bounds differ from reviewed v1")
    elif expected_configuration == "pendulum_detached" and any(
        key in document for key in pendulum_keys
    ):
        raise ValueError("detached experiment must not specify pendulum bounds")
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
        maximum_pulse_speed_rad_s=pulse_speed,
        minimum_battery_voltage_v=document["minimum_battery_voltage_v"],
        maximum_battery_voltage_v=document["maximum_battery_voltage_v"],
        conditions=conditions,
        mechanism_configuration=document["mechanism_configuration"],
        pendulum_down_min_count=document.get("pendulum_down_min_count"),
        pendulum_down_max_count=document.get("pendulum_down_max_count"),
        pendulum_settle_counts=document.get("pendulum_settle_counts"),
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


def select_pulse(plan, pulse_index):
    """Select exactly one existing reviewed pulse for evidence recovery.

    This deliberately accepts only a generated plan index: it cannot introduce
    a new duty, duration, sign, recipe ID, or other motor authority.
    """
    selected = tuple(pulse for pulse in plan if pulse.index == pulse_index)
    if len(selected) != 1:
        raise ValueError(f"pulse index must be between 1 and {len(plan)}")
    return selected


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
        "maximum_abs_arm_speed_rad_s": experiment.maximum_pulse_speed_rad_s,
        "minimum_battery_voltage_v": experiment.minimum_battery_voltage_v,
        "maximum_battery_voltage_v": experiment.maximum_battery_voltage_v,
        "terminal_bridge_mode": pulse.condition.terminal_bridge_mode,
        "cooldown_ms": 5000,
    }
    if pulse.condition.terminal_duration_ms:
        recipe["terminal_duration_ms"] = pulse.condition.terminal_duration_ms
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
        "pendulum_adc": int(status["pendulum_adc"]),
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
    """Wait for connectable IPC while also detecting early child failure.

    Testing only ``Path.exists()`` is insufficient between one-shot daemons:
    the previous daemon's socket inode can remain briefly after shutdown. A
    successful local connection proves the newly started listener is ready.
    """
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if process.poll() is not None:
            raise RuntimeError("native daemon exited before IPC readiness")
        probe = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        try:
            probe.connect(str(path))
            return
        except OSError:
            # Missing and connection-refused sockets are both normal while the
            # new daemon removes its predecessor's inode and begins listening.
            pass
        finally:
            probe.close()
        time.sleep(0.05)
    raise RuntimeError("native daemon IPC readiness timeout")


def _wait_for_completion(client, experiment, pulse):
    """Renew authority and return the first completed pulse status."""
    controlled_duration_s = (
        pulse.condition.duration_ms + pulse.condition.terminal_duration_ms
    ) / 1000.0
    deadline = time.monotonic() + controlled_duration_s + 3.0
    renewal_sequence = 1
    next_renewal = time.monotonic() + 0.1
    while time.monotonic() < deadline:
        status = client.status()
        # Native acquisition owns the two-sample voltage transient filter and
        # will expose sustained violations as a sticky fault. The Python poll
        # may observe the tolerated first sample and must not reintroduce a
        # stricter single-sample abort here.
        values = _check_status(status, experiment, require_battery=False)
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


def settling_window_is_valid(samples, experiment):
    """Return whether a full sample window represents the requested rest state.

    Keeping this decision independent of clocks and IPC makes the attached
    pendulum position/stability gate directly testable on the development host.
    """
    if not samples:
        return False
    counts = [sample[1] for sample in samples]
    speeds = [sample[2] for sample in samples]
    if max(counts) - min(counts) > experiment.encoder_settle_counts:
        return False
    if max(speeds) > experiment.maximum_settled_speed_rad_s:
        return False
    if experiment.mechanism_configuration == "pendulum_attached":
        pendulum = [sample[3] for sample in samples]
        if not all(
            experiment.pendulum_down_min_count
            <= count
            <= experiment.pendulum_down_max_count
            for count in pendulum
        ):
            return False
        if max(pendulum) - min(pendulum) > experiment.pendulum_settle_counts:
            return False
    return True


def _wait_until_settled(client, experiment, minimum_wait_s, require_battery=False):
    """Require elapsed pause and a full quiet arm/pendulum sample window."""
    start = time.monotonic()
    samples = collections.deque()
    while time.monotonic() - start <= experiment.maximum_settle_s:
        now = time.monotonic()
        status = client.status()
        values = _check_status(status, experiment, require_battery=require_battery)
        samples.append(
            (
                now,
                values["arm_count"],
                abs(values["arm_velocity_rad_s"]),
                values["pendulum_adc"],
            )
        )
        while samples and now - samples[0][0] > experiment.settled_window_s:
            samples.popleft()
        elapsed = now - start
        window_full = (
            samples and now - samples[0][0] >= 0.9 * experiment.settled_window_s
        )
        if (
            elapsed >= minimum_wait_s
            and window_full
            and settling_window_is_valid(samples, experiment)
        ):
            return status
        time.sleep(0.1)
    raise RuntimeError("mechanism did not satisfy the settling criterion")


def _write_progress(path, experiment, plan, completed):
    """Atomically preserve the plan and every completed terminal observation."""
    payload = {
        "schema_version": 1,
        "experiment_id": experiment.experiment_id,
        "mechanism_configuration": experiment.mechanism_configuration,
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
                # Require a complete quiet window before granting START. This
                # also checks battery strictly and, for the attached profile,
                # proves the pendulum is hanging down away from its dead zone.
                pre_status = _wait_until_settled(
                    client,
                    experiment,
                    experiment.settled_window_s,
                    require_battery=True,
                )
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
                # The runner must be root to own M1, but evidence should remain
                # readable by the ordinary repository account afterward.
                native_log.chmod(0o644)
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
    parser.add_argument(
        "--pulse-index",
        type=int,
        help="execute or render only this existing deterministic plan entry",
    )
    arguments = parser.parse_args(argv)
    experiment = load_experiment(arguments.experiment)
    plan = build_plan(experiment)
    if arguments.pulse_index is not None:
        plan = select_pulse(plan, arguments.pulse_index)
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
