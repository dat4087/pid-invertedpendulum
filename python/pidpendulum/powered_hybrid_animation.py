"""Render measured Blue swing-up/capture/balance telemetry as an animation.

Unlike the simulation renderers, this module never reruns a plant model.  Link
angles, controller mode, duty, and battery voltage all come directly from one
immutable native JSONL log.  The self-contained HTML player supports pause,
resume, single-frame stepping, and timeline scrubbing for offline review.
"""

from __future__ import annotations

import argparse
import json
import math
import pathlib

import numpy as np

from pidpendulum.contracts import ControllerMode
from pidpendulum.simulator.balance_animation import animation_output_format
from pidpendulum.simulator.balance_design import load_balance_plant_profile
from pidpendulum.simulator.mechanism_visualization import create_mechanism_view
from pidpendulum.simulator.swing_up_animation import frame_indices


def load_powered_trajectory(path):
    """Load complete telemetry and trim leading disarmed/countdown releases."""
    records = [
        json.loads(line)
        for line in pathlib.Path(path).read_text(encoding="utf-8").splitlines()
        if line.strip()
    ]
    metadata = [record for record in records if record.get("type") == "metadata"]
    summaries = [record for record in records if record.get("type") == "summary"]
    telemetry = [record for record in records if record.get("type") == "telemetry"]
    if len(metadata) != 1 or metadata[0].get("recipe_id") != (
        "powered-hybrid-effective-v2"
    ):
        raise ValueError("animation input is not an effective-v2 powered log")
    if len(summaries) != 1 or summaries[0].get("dropped_records") != 0:
        raise ValueError("animation input is incomplete or dropped records")
    if len(telemetry) < 2:
        raise ValueError("powered animation requires at least two telemetry records")
    first_powered = next(
        (
            index
            for index, record in enumerate(telemetry)
            if abs(record["applied_duty"]) > 1e-12
        ),
        None,
    )
    if first_powered is None:
        raise ValueError("powered animation log never energized the motor")
    selected = telemetry[first_powered:]
    times_ns = np.asarray([record["release_time_ns"] for record in selected])
    if np.any(np.diff(times_ns) <= 0):
        raise ValueError("telemetry release times must increase strictly")
    return tuple(selected)


def render_powered_hybrid_animation(
    input_path,
    output_path,
    frames_per_second=15.0,
):
    """Write an interactive HTML or GIF from one measured powered trajectory."""
    import matplotlib as mpl
    from matplotlib import pyplot as plt
    from matplotlib.animation import FuncAnimation, PillowWriter

    records = load_powered_trajectory(input_path)
    times = np.asarray([record["release_time_ns"] for record in records], dtype=float)
    times = (times - times[0]) * 1e-9
    sample_interval_s = float(np.median(np.diff(times)))
    indices = frame_indices(len(records), sample_interval_s, frames_per_second)
    arm_angles = np.asarray([record["arm_position_rad"] for record in records])
    pendulum_angles = np.asarray(
        [record["pendulum_position_rad"] for record in records]
    )
    upright_errors_deg = np.degrees(
        [
            math.atan2(math.sin(angle - math.pi), math.cos(angle - math.pi))
            for angle in pendulum_angles
        ]
    )
    arm_excursions_deg = np.degrees(arm_angles - arm_angles[0])
    duties = np.asarray([record["applied_duty"] for record in records])
    batteries = np.asarray([record["battery_v"] for record in records])
    modes = tuple(ControllerMode(record["controller_phase"]) for record in records)

    parameters, _profile_id = load_balance_plant_profile(
        "config/plant/restrained_decay_v1.yaml"
    )
    figure = plt.figure(figsize=(13.5, 8))
    mechanism_axis = figure.add_subplot(1, 2, 1, projection="3d")
    telemetry_grid = figure.add_gridspec(4, 1, left=0.61, right=0.97)
    error_axis = figure.add_subplot(telemetry_grid[0, 0])
    arm_axis = figure.add_subplot(telemetry_grid[1, 0], sharex=error_axis)
    duty_axis = figure.add_subplot(telemetry_grid[2, 0], sharex=error_axis)
    battery_axis = figure.add_subplot(telemetry_grid[3, 0], sharex=error_axis)

    mechanism = create_mechanism_view(
        mechanism_axis, parameters.arm_radius_m, parameters.pendulum_length_m
    )
    mechanism_label = mechanism_axis.text2D(
        0.02, 0.95, "", transform=mechanism_axis.transAxes
    )
    error_axis.plot(times, upright_errors_deg, color="tab:purple")
    error_axis.axhline(0.0, color="black", linewidth=0.6)
    error_axis.set_ylabel("upright error (deg)")
    arm_axis.plot(times, arm_excursions_deg, color="tab:orange")
    arm_axis.set_ylabel("arm excursion (deg)")
    duty_axis.step(times, duties, where="post", color="tab:blue")
    duty_axis.set_ylabel("applied duty")
    battery_axis.plot(times, batteries, color="tab:red")
    battery_axis.set_ylabel("battery (V)")
    battery_axis.set_xlabel("powered-run time (s)")
    axes = (error_axis, arm_axis, duty_axis, battery_axis)
    for axis in axes:
        axis.grid(True)
    cursors = [axis.axvline(0.0, color="tab:green") for axis in axes]
    value_labels = [
        axis.text(
            0.02,
            0.84,
            "",
            transform=axis.transAxes,
            color="darkgreen",
            bbox={"boxstyle": "round,pad=0.15", "facecolor": "white", "alpha": 0.8},
        )
        for axis in axes
    ]
    time_label = battery_axis.text(
        0.73,
        0.84,
        "",
        transform=battery_axis.transAxes,
        color="darkgreen",
        bbox={"boxstyle": "round,pad=0.2", "facecolor": "white", "alpha": 0.8},
    )
    figure.suptitle("Measured BeagleBone Blue swing-up, capture, and sustained balance")

    def update(source_index):
        """Move measured links and synchronize telemetry annotations."""
        mechanism_artists = mechanism.update(
            arm_angles[source_index], pendulum_angles[source_index]
        )
        time_s = times[source_index]
        mode = modes[source_index]
        mechanism_label.set_text(
            f"t={time_s:.3f} s\nmode={mode.name}\n"
            f"error={upright_errors_deg[source_index]:+.2f} deg"
        )
        values = (
            f"{upright_errors_deg[source_index]:+.2f} deg",
            f"{arm_excursions_deg[source_index]:+.2f} deg",
            f"{duties[source_index]:+.3f}",
            f"{batteries[source_index]:.3f} V",
        )
        for cursor, label, value in zip(cursors, value_labels, values, strict=True):
            cursor.set_xdata([time_s, time_s])
            label.set_text(value)
        time_label.set_text(f"t = {time_s:.3f} s")
        return (
            mechanism_artists
            + (mechanism_label, time_label)
            + tuple(cursors)
            + tuple(value_labels)
        )

    animation = FuncAnimation(
        figure,
        update,
        frames=indices,
        interval=1000.0 / frames_per_second,
        blit=False,
    )
    selected_output = pathlib.Path(output_path)
    selected_output.parent.mkdir(parents=True, exist_ok=True)
    if animation_output_format(selected_output) == "gif":
        animation.save(
            selected_output, writer=PillowWriter(fps=frames_per_second), dpi=90
        )
    else:
        with mpl.rc_context({"animation.embed_limit": 64.0}):
            selected_output.write_text(
                animation.to_jshtml(
                    fps=frames_per_second,
                    embed_frames=True,
                    default_mode="once",
                ),
                encoding="utf-8",
            )
    plt.close(figure)
    return {
        "sample_count": len(records),
        "duration_s": float(times[-1]),
        "frame_count": len(indices),
    }


def main(argv=None):
    """Select a measured JSONL log, output artifact, and playback frame rate."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", required=True, type=pathlib.Path)
    parser.add_argument("--output", required=True, type=pathlib.Path)
    parser.add_argument("--fps", type=float, default=15.0)
    arguments = parser.parse_args(argv)
    summary = render_powered_hybrid_animation(
        arguments.input, arguments.output, arguments.fps
    )
    print(
        f"OK animation={arguments.output} samples={summary['sample_count']} "
        f"frames={summary['frame_count']} duration_s={summary['duration_s']:.3f}"
    )


if __name__ == "__main__":
    main()
