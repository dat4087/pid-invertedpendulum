"""Render interactive simulation-only swing-up/capture/balance motion.

The self-contained HTML player uses the same versioned hybrid evaluation path
as tests. It shows the three-dimensional Furuta mechanism plus upright error,
mode, signed duty, and modeled current. Plant truth is visualization-only and
never enters either swing-up or balance feedback.
"""

import argparse
import math
import pathlib

import numpy as np

from pidpendulum.contracts import ControllerMode

from .balance_animation import animation_output_format
from .balance_design import load_balance_plant_profile
from .balance_evaluation import load_upright_observer_config
from .hybrid_evaluation import load_hybrid_config, run_hybrid_evaluation
from .mechanism_visualization import create_mechanism_view
from .swing_up_animation import frame_indices


def render_hybrid_animation(
    hybrid_config_path,
    observer_config_path,
    output_path,
    controller_implementation="python",
    frames_per_second=15.0,
):
    """Run one hybrid evaluation and write interactive HTML or fixed GIF.

    The HTML is deliberately self-contained for offline engineering review.
    Its 15-second, multi-axis trajectory can exceed Matplotlib's 20 MiB default
    embedding limit, so this renderer permits up to 64 MiB rather than silently
    dropping late frames. The generated artifact remains excluded from Git.
    """
    import matplotlib as mpl
    from matplotlib import pyplot as plt
    from matplotlib.animation import FuncAnimation, PillowWriter

    config = load_hybrid_config(hybrid_config_path)
    observer = load_upright_observer_config(observer_config_path)
    summary, result, modes = run_hybrid_evaluation(
        config, observer, controller_implementation
    )
    records = result.records
    times = np.array([record.release_time_ns * 1e-9 for record in records])
    indices = frame_indices(
        len(records), float(np.median(np.diff(times))), frames_per_second
    )
    arm_angles = np.array([record.true_state.arm_position_rad for record in records])
    pendulum_angles = np.array(
        [record.true_state.pendulum_position_rad for record in records]
    )
    upright_errors_deg = np.degrees(
        [
            math.atan2(math.sin(angle - math.pi), math.cos(angle - math.pi))
            for angle in pendulum_angles
        ]
    )
    duties = np.array([record.applied_action.duty for record in records])
    currents = np.array([record.motor_current_a for record in records])
    mode_values = np.array([int(mode) for mode in modes])

    # Rendering consumes the corrected plant geometry. Pendulum length remains
    # distinct from its COM distance and independently estimated pivot inertia.
    parameters, _profile_id = load_balance_plant_profile(config.plant_profile_path)
    arm_radius_m = parameters.arm_radius_m
    pendulum_length_m = parameters.pendulum_length_m
    figure = plt.figure(figsize=(13.5, 8))
    mechanism_axis = figure.add_subplot(1, 2, 1, projection="3d")
    telemetry_grid = figure.add_gridspec(4, 1, left=0.61, right=0.97)
    error_axis = figure.add_subplot(telemetry_grid[0, 0])
    mode_axis = figure.add_subplot(telemetry_grid[1, 0], sharex=error_axis)
    duty_axis = figure.add_subplot(telemetry_grid[2, 0], sharex=error_axis)
    current_axis = figure.add_subplot(telemetry_grid[3, 0], sharex=error_axis)

    mechanism = create_mechanism_view(mechanism_axis, arm_radius_m, pendulum_length_m)
    mechanism_label = mechanism_axis.text2D(
        0.02, 0.95, "", transform=mechanism_axis.transAxes
    )

    error_axis.plot(times, upright_errors_deg, color="tab:purple")
    error_axis.axhline(0.0, color="black", linewidth=0.6)
    error_axis.set_ylabel("upright error (deg)")
    mode_axis.step(times, mode_values, where="post", color="tab:green")
    displayed_modes = (
        ControllerMode.SWING_UP,
        ControllerMode.CAPTURE,
        ControllerMode.BALANCE,
        ControllerMode.FAULT,
    )
    mode_axis.set_yticks(
        [int(mode) for mode in displayed_modes],
        [mode.name for mode in displayed_modes],
    )
    mode_axis.set_ylabel("mode")
    duty_axis.step(times, duties, where="post", color="tab:blue")
    duty_axis.set_ylabel("duty")
    current_axis.plot(times, currents, color="tab:red")
    current_axis.axhline(1.0, color="black", linestyle="--", linewidth=0.8)
    current_axis.axhline(-1.0, color="black", linestyle="--", linewidth=0.8)
    current_axis.set_ylabel("current (A)")
    current_axis.set_xlabel("simulation time (s)")
    axes = (error_axis, mode_axis, duty_axis, current_axis)
    for axis in axes:
        axis.grid(True)
    cursors = [axis.axvline(0.0, color="tab:green") for axis in axes]
    time_label = current_axis.text(
        0.76,
        0.86,
        "",
        transform=current_axis.transAxes,
        color="darkgreen",
        bbox={"boxstyle": "round,pad=0.2", "facecolor": "white", "alpha": 0.8},
    )
    figure.suptitle(
        f"Hybrid swing-up ({controller_implementation} balance): "
        f"accepted={summary.accepted}, final={summary.final_mode}"
    )

    def update(source_index):
        """Update mechanism, mode/time labels, and synchronized cursors."""
        theta = arm_angles[source_index]
        alpha = pendulum_angles[source_index]
        mechanism_artists = mechanism.update(theta, alpha)
        time_s = times[source_index]
        mechanism_label.set_text(
            f"t={time_s:.3f} s\nmode={modes[source_index].name}\n"
            f"error={upright_errors_deg[source_index]:+.2f} deg"
        )
        time_label.set_text(f"t = {time_s:.3f} s")
        for cursor in cursors:
            cursor.set_xdata([time_s, time_s])
        return (
            mechanism_artists
            + (
                mechanism_label,
                time_label,
            )
            + tuple(cursors)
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
        # Use a local rc context so importing this module never changes other
        # plots. Without the larger bound, `to_jshtml` only warns and emits an
        # apparently valid player whose final portion is missing.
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
    return summary


def main(argv=None):
    """Select hybrid/observer profiles, balance implementation, and output."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True, type=pathlib.Path)
    parser.add_argument("--observer-config", required=True, type=pathlib.Path)
    parser.add_argument("--output", required=True, type=pathlib.Path)
    parser.add_argument("--controller", choices=("python", "native"), default="python")
    parser.add_argument("--fps", type=float, default=15.0)
    arguments = parser.parse_args(argv)
    summary = render_hybrid_animation(
        arguments.config,
        arguments.observer_config,
        arguments.output,
        arguments.controller,
        arguments.fps,
    )
    print(
        f"OK animation={arguments.output} accepted={summary.accepted} "
        f"capture_s={summary.first_capture_time_s}"
    )


if __name__ == "__main__":
    main()
