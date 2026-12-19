"""Render a completed swing-up evaluation case as a geometry/telemetry GIF.

The animation reads an immutable JSON result rather than rerunning simulation.
Its three-dimensional mechanism view uses the project's Furuta coordinates:
the arm rotates horizontally, and the pendulum swings in the vertical plane
tangent to the arm's circular path.  Telemetry panels make energy, wrapped
upright error, and motor duty visible at the same playback time.
"""

import argparse
import json
import math
import pathlib

import numpy as np

from .mechanism_visualization import create_mechanism_view


def select_case(payload, duty_limit, arm_position_gain):
    """Return the unique result case matching both requested sweep coordinates."""
    matches = [
        case
        for case in payload["cases"]
        if math.isclose(case["summary"]["duty_limit"], duty_limit, abs_tol=1e-12)
        and math.isclose(
            case["summary"]["arm_position_gain"],
            arm_position_gain,
            abs_tol=1e-12,
        )
    ]
    if len(matches) != 1:
        raise ValueError("duty and arm-position gain must identify exactly one case")
    return matches[0]


def frame_indices(trace_length, source_period_s, frames_per_second):
    """Select stable source indices that preserve the simulated playback rate."""
    if trace_length < 2:
        raise ValueError("animation trace must contain at least two samples")
    if source_period_s <= 0.0 or frames_per_second <= 0.0:
        raise ValueError("source period and frame rate must be positive")
    stride = max(1, round(1.0 / (source_period_s * frames_per_second)))
    indices = list(range(0, trace_length, stride))
    if indices[-1] != trace_length - 1:
        indices.append(trace_length - 1)
    return tuple(indices)


def render_swing_up_animation(
    result_path,
    output_path,
    duty_limit,
    arm_position_gain,
    frames_per_second=15.0,
):
    """Write one real-time-speed GIF for a selected completed evaluation case."""
    from matplotlib import pyplot as plt
    from matplotlib.animation import FuncAnimation, PillowWriter

    with pathlib.Path(result_path).open() as stream:
        payload = json.load(stream)
    case = select_case(payload, duty_limit, arm_position_gain)
    trace = case["trace"]
    times = np.array([sample["time_s"] for sample in trace])
    if not np.all(np.diff(times) > 0.0):
        raise ValueError("animation source timestamps must increase strictly")
    source_period_s = float(np.median(np.diff(times)))
    indices = frame_indices(len(trace), source_period_s, frames_per_second)

    arm_angles = np.array([sample["arm_position_rad"] for sample in trace])
    pendulum_angles = np.array([sample["pendulum_position_rad"] for sample in trace])
    energy = np.array([sample["pendulum_energy_fraction"] for sample in trace])
    duty = np.array([sample["duty"] for sample in trace])
    upright_error = np.array(
        [
            math.atan2(math.sin(angle - math.pi), math.cos(angle - math.pi))
            for angle in pendulum_angles
        ]
    )

    plant = payload["plant_profile"]["parameters"]
    arm_radius_m = float(plant["arm_radius_m"])
    pendulum_length_m = float(plant["pendulum_length_m"])

    figure = plt.figure(figsize=(11, 6.5))
    mechanism_axis = figure.add_subplot(1, 2, 1, projection="3d")
    telemetry_grid = figure.add_gridspec(2, 1, left=0.54, right=0.97)
    energy_axis = figure.add_subplot(telemetry_grid[0, 0])
    duty_axis = figure.add_subplot(telemetry_grid[1, 0], sharex=energy_axis)

    mechanism = create_mechanism_view(mechanism_axis, arm_radius_m, pendulum_length_m)
    time_label = mechanism_axis.text2D(
        0.03, 0.95, "", transform=mechanism_axis.transAxes
    )

    energy_axis.plot(times, energy, color="tab:green", label="pendulum energy")
    energy_axis.plot(
        times,
        np.abs(upright_error) / math.pi,
        color="tab:purple",
        label="upright error / pi",
    )
    energy_axis.axhline(1.0, color="black", linestyle="--", linewidth=0.8)
    energy_axis.set_ylabel("normalized value")
    energy_axis.grid(True)
    energy_axis.legend(loc="upper right")
    duty_axis.step(times, duty, where="post", color="tab:blue")
    duty_axis.axhline(0.0, color="black", linewidth=0.6)
    duty_axis.set_ylabel("applied duty")
    duty_axis.set_xlabel("simulation time (s)")
    duty_axis.grid(True)
    energy_cursor = energy_axis.axvline(0.0, color="tab:red", linewidth=1.0)
    duty_cursor = duty_axis.axvline(0.0, color="tab:red", linewidth=1.0)

    summary = case["summary"]
    figure.suptitle(
        "Simulation-only swing-up: "
        f"{100.0 * duty_limit:g}% duty, arm Kp={arm_position_gain:g}; "
        f"capture={summary['capture_ready']}"
    )

    def update(source_index):
        """Update mechanism geometry and telemetry cursors for one source sample."""
        theta = arm_angles[source_index]
        alpha = pendulum_angles[source_index]
        mechanism_artists = mechanism.update(theta, alpha)
        time_s = times[source_index]
        time_label.set_text(
            f"t={time_s:5.2f} s\narm={theta:6.2f} rad\npendulum={alpha:6.2f} rad"
        )
        energy_cursor.set_xdata([time_s, time_s])
        duty_cursor.set_xdata([time_s, time_s])
        return mechanism_artists + (
            time_label,
            energy_cursor,
            duty_cursor,
        )

    animation = FuncAnimation(
        figure,
        update,
        frames=indices,
        interval=1000.0 / frames_per_second,
        blit=False,
    )
    output_path = pathlib.Path(output_path)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    animation.save(output_path, writer=PillowWriter(fps=frames_per_second), dpi=90)
    plt.close(figure)


def main(argv=None):
    """Parse one result/case selection and render its GIF animation."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--result", required=True, type=pathlib.Path)
    parser.add_argument("--output", required=True, type=pathlib.Path)
    parser.add_argument("--duty", required=True, type=float)
    parser.add_argument("--arm-position-gain", required=True, type=float)
    parser.add_argument("--fps", type=float, default=15.0)
    arguments = parser.parse_args(argv)
    render_swing_up_animation(
        arguments.result,
        arguments.output,
        arguments.duty,
        arguments.arm_position_gain,
        arguments.fps,
    )
    print(f"OK animation={arguments.output}")


if __name__ == "__main__":
    main()
