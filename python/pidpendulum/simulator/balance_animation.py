"""Render balance robustness as a GIF or self-contained interactive HTML.

The selected case is loaded from versioned YAML and executed through the same
nonlinear sensor-in-loop path as the robustness evaluation. The animation is a
visualization aid: plant truth drives the drawing and plots, while the simulated
controller continues to receive only quantized, estimated state.
"""

import argparse
import math
import pathlib

import numpy as np

from .balance_evaluation import (
    load_balance_config,
    load_balance_robustness_config,
    load_upright_observer_config,
    simulate_balance_case,
)
from .mechanics import MechanicalParameters
from .swing_up_animation import frame_indices


def select_robustness_case(config, case_id):
    """Return the unique configured case with the requested stable identity."""
    matches = [case for case in config.cases if case.case_id == case_id]
    if len(matches) != 1:
        raise ValueError("case identity must select exactly one robustness case")
    return matches[0]


def animation_output_format(output_path):
    """Map the output suffix to a supported renderer or reject ambiguity."""
    suffix = pathlib.Path(output_path).suffix.lower()
    if suffix == ".gif":
        return "gif"
    if suffix in (".html", ".htm"):
        return "html"
    raise ValueError("animation output must end in .gif, .html, or .htm")


def render_balance_animation(
    nominal_config_path,
    robustness_config_path,
    case_id,
    offset_deg,
    output_path,
    frames_per_second=15.0,
    observer_config_path=None,
    controller_implementation="python",
):
    """Simulate one configured case and write GIF or interactive HTML output.

    Supplying ``observer_config_path`` selects the position-observer controller;
    omitting it preserves the filtered-derivative baseline for comparisons.
    HTML embeds every frame and the JavaScript player in one portable file. Its
    controls provide play/pause, single-frame stepping, timeline seeking to a
    specific simulated time, and playback-speed adjustment without a server.
    """
    from matplotlib import pyplot as plt
    from matplotlib.animation import FuncAnimation, PillowWriter

    nominal = load_balance_config(nominal_config_path)
    robustness = load_balance_robustness_config(robustness_config_path)
    case = select_robustness_case(robustness, case_id)
    if offset_deg not in robustness.signed_offsets_deg:
        raise ValueError("offset must be one of the versioned robustness offsets")
    observer = (
        load_upright_observer_config(observer_config_path)
        if observer_config_path is not None
        else None
    )
    summary, result = simulate_balance_case(
        nominal,
        offset_deg,
        case,
        use_observer=observer is not None,
        observer_config=observer,
        controller_implementation=controller_implementation,
    )
    records = result.records
    times = np.array([record.release_time_ns * 1e-9 for record in records])
    source_period_s = float(np.median(np.diff(times)))
    indices = frame_indices(len(records), source_period_s, frames_per_second)
    arm_angles = np.array([record.true_state.arm_position_rad for record in records])
    pendulum_angles = np.array(
        [record.true_state.pendulum_position_rad for record in records]
    )
    upright_errors = np.array(
        [
            math.atan2(math.sin(angle - math.pi), math.cos(angle - math.pi))
            for angle in pendulum_angles
        ]
    )
    duties = np.array([record.applied_action.duty for record in records])
    currents = np.array([record.motor_current_a for record in records])

    parameters = MechanicalParameters()
    arm_radius_m = parameters.arm_radius_m
    pendulum_length_m = 2.0 * parameters.pendulum_com_m
    extent = 1.15 * (arm_radius_m + pendulum_length_m)
    # The 3D z label projects beyond its nominal subplot bounds. A wider figure
    # and explicit gutter keep it from obscuring telemetry y-axis labels.
    figure = plt.figure(figsize=(12.5, 7))
    mechanism_axis = figure.add_subplot(1, 2, 1, projection="3d")
    telemetry_grid = figure.add_gridspec(3, 1, left=0.62, right=0.97)
    error_axis = figure.add_subplot(telemetry_grid[0, 0])
    duty_axis = figure.add_subplot(telemetry_grid[1, 0], sharex=error_axis)
    current_axis = figure.add_subplot(telemetry_grid[2, 0], sharex=error_axis)

    mechanism_axis.set_xlim(-extent, extent)
    mechanism_axis.set_ylim(-extent, extent)
    mechanism_axis.set_zlim(-1.15 * pendulum_length_m, 1.15 * pendulum_length_m)
    mechanism_axis.set_box_aspect((2, 2, 1.4))
    mechanism_axis.set_xlabel("x (m)")
    mechanism_axis.set_ylabel("y (m)")
    mechanism_axis.set_zlabel("z (m)")
    mechanism_axis.set_title("Furuta mechanism")
    mechanism_axis.view_init(elev=24, azim=-55)
    mechanism_axis.plot([0.0], [0.0], [0.0], marker="o", color="black")
    (arm_line,) = mechanism_axis.plot([], [], [], linewidth=5, color="tab:blue")
    (pendulum_line,) = mechanism_axis.plot([], [], [], linewidth=4, color="tab:orange")
    (pendulum_tip,) = mechanism_axis.plot(
        [], [], [], marker="o", markersize=7, color="tab:red"
    )
    time_label = mechanism_axis.text2D(
        0.03, 0.95, "", transform=mechanism_axis.transAxes
    )

    error_axis.plot(times, np.degrees(upright_errors), color="tab:purple")
    error_axis.axhline(0.0, color="black", linewidth=0.6)
    error_axis.set_ylabel("upright error (deg)")
    duty_axis.step(times, duties, where="post", color="tab:blue")
    duty_axis.set_ylabel("duty")
    current_axis.plot(times, currents, color="tab:red")
    current_axis.axhline(1.0, color="black", linestyle="--", linewidth=0.8)
    current_axis.axhline(-1.0, color="black", linestyle="--", linewidth=0.8)
    current_axis.set_ylabel("current (A)")
    current_axis.set_xlabel("simulation time (s)")
    for axis in (error_axis, duty_axis, current_axis):
        axis.grid(True)
    cursors = [
        axis.axvline(0.0, color="tab:green")
        for axis in (error_axis, duty_axis, current_axis)
    ]
    telemetry_values = (
        np.degrees(upright_errors),
        duties,
        currents,
    )
    telemetry_formats = ("{:+.2f} deg", "{:+.3f}", "{:+.3f} A")
    # A marker and nearby label make the cursor's interpoland explicit. These
    # use the actual recorded sample at each frame rather than visual estimates
    # from line thickness or axis ticks.
    sample_markers = [
        axis.plot([times[0]], [values[0]], marker="o", color="tab:green")[0]
        for axis, values in zip(
            (error_axis, duty_axis, current_axis), telemetry_values, strict=True
        )
    ]
    value_annotations = [
        axis.annotate(
            value_format.format(values[0]),
            xy=(times[0], values[0]),
            xytext=(7, 7),
            textcoords="offset points",
            color="darkgreen",
            fontsize=8,
            bbox={"boxstyle": "round,pad=0.2", "facecolor": "white", "alpha": 0.8},
        )
        for axis, values, value_format in zip(
            (error_axis, duty_axis, current_axis),
            telemetry_values,
            telemetry_formats,
            strict=True,
        )
    ]
    # Time is common to all telemetry panels, so show it exactly once rather
    # than repeating the same x-coordinate beside every green cursor.
    plot_time_label = current_axis.text(
        0.76,
        0.90,
        f"t = {times[0]:.3f} s",
        transform=current_axis.transAxes,
        color="darkgreen",
        bbox={"boxstyle": "round,pad=0.2", "facecolor": "white", "alpha": 0.8},
    )
    architecture = (
        f"{controller_implementation} position observer"
        if observer is not None
        else "python filtered derivative"
    )
    figure.suptitle(
        f"Balance robustness ({architecture}): {case_id}, {offset_deg:+g} deg; "
        f"settled={summary.settled}, aborted={summary.aborted}"
    )

    def update(source_index):
        """Update mechanism geometry and all telemetry cursors for one frame."""
        theta = arm_angles[source_index]
        alpha = pendulum_angles[source_index]
        pivot = np.array(
            [arm_radius_m * math.cos(theta), arm_radius_m * math.sin(theta), 0.0]
        )
        tangent = np.array([-math.sin(theta), math.cos(theta), 0.0])
        tip = pivot + pendulum_length_m * math.sin(alpha) * tangent
        tip[2] = -pendulum_length_m * math.cos(alpha)
        arm_line.set_data_3d([0.0, pivot[0]], [0.0, pivot[1]], [0.0, 0.0])
        pendulum_line.set_data_3d(
            [pivot[0], tip[0]], [pivot[1], tip[1]], [pivot[2], tip[2]]
        )
        pendulum_tip.set_data_3d([tip[0]], [tip[1]], [tip[2]])
        time_s = times[source_index]
        time_label.set_text(
            f"t={time_s:4.2f} s\nerror={math.degrees(upright_errors[source_index]):+6.2f} deg"
        )
        for cursor in cursors:
            cursor.set_xdata([time_s, time_s])
        for marker, annotation, values, value_format in zip(
            sample_markers,
            value_annotations,
            telemetry_values,
            telemetry_formats,
            strict=True,
        ):
            value = values[source_index]
            marker.set_data([time_s], [value])
            annotation.xy = (time_s, value)
            annotation.set_text(value_format.format(value))
        plot_time_label.set_text(f"t = {time_s:.3f} s")
        primary_artists = (
            arm_line,
            pendulum_line,
            pendulum_tip,
            time_label,
            plot_time_label,
        )
        return (
            primary_artists
            + tuple(cursors)
            + tuple(sample_markers)
            + tuple(value_annotations)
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
    output_format = animation_output_format(selected_output)
    if output_format == "gif":
        animation.save(
            selected_output, writer=PillowWriter(fps=frames_per_second), dpi=90
        )
    else:
        # `to_jshtml` supplies a scrubber whose frame labels map linearly to the
        # real-time frame schedule. The mechanism label shows exact simulation
        # time after seeking, including the deliberately appended final frame.
        html = animation.to_jshtml(
            fps=frames_per_second,
            embed_frames=True,
            default_mode="once",
        )
        selected_output.write_text(html, encoding="utf-8")
    plt.close(figure)
    return summary


def main(argv=None):
    """Select versioned inputs, case, offset, and GIF/HTML destination."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--nominal-config", required=True, type=pathlib.Path)
    parser.add_argument("--robustness-config", required=True, type=pathlib.Path)
    parser.add_argument("--case", required=True)
    parser.add_argument("--offset-deg", required=True, type=float)
    parser.add_argument("--output", required=True, type=pathlib.Path)
    parser.add_argument("--fps", type=float, default=15.0)
    parser.add_argument(
        "--observer-config",
        type=pathlib.Path,
        help="select the position observer using this versioned tuning",
    )
    parser.add_argument(
        "--controller",
        choices=("python", "native"),
        default="python",
        help="select reference Python or deployable native C++ feedback",
    )
    arguments = parser.parse_args(argv)
    summary = render_balance_animation(
        arguments.nominal_config,
        arguments.robustness_config,
        arguments.case,
        arguments.offset_deg,
        arguments.output,
        arguments.fps,
        arguments.observer_config,
        arguments.controller,
    )
    print(
        f"OK animation={arguments.output} settled={summary.settled} "
        f"aborted={summary.aborted}"
    )


if __name__ == "__main__":
    main()
