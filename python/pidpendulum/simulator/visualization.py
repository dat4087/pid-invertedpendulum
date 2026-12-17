"""Standard plots sampled independently from the 200 Hz control record.

Plotting reads completed immutable results and never participates in simulation
scheduling. Matplotlib is imported lazily so headless tests and replay tools do
not initialize a graphical backend.
"""


def visualization_records(result):
    """Return deterministic records selected at the configured render rate."""
    return tuple(result.records[index] for index in result.visualization_ticks)


def plot_standard(result):
    """Plot true angles, applied duty, and modeled motor electrical values.

    Truth is clearly selected here because this is a simulator-development
    plot. Hardware-comparable plots will use estimated state and raw sensors.
    The caller owns display, saving, and closing of the returned figure.
    """
    import matplotlib.pyplot as plt

    records = result.records
    time_s = [record.release_time_ns / 1e9 for record in records]
    figure, axes = plt.subplots(3, 1, sharex=True, figsize=(9, 8))
    axes[0].plot(time_s, [record.true_state.arm_position_rad for record in records])
    axes[0].plot(
        time_s, [record.true_state.pendulum_position_rad for record in records]
    )
    axes[0].set_ylabel("angle (rad)")
    axes[0].legend(("arm", "pendulum"))
    axes[1].step(
        time_s,
        [record.applied_action.duty for record in records],
        where="post",
    )
    axes[1].set_ylabel("duty")
    # Voltage and current use separate axes because their units and useful
    # scales differ. Matching colors to their axis labels keeps the overlay
    # readable without altering the underlying control-rate samples.
    voltage_axis = axes[2]
    current_axis = voltage_axis.twinx()
    voltage_axis.step(
        time_s,
        [record.motor_voltage_v for record in records],
        where="post",
        color="tab:blue",
        label="motor voltage",
    )
    current_axis.plot(
        time_s,
        [record.motor_current_a for record in records],
        color="tab:red",
        label="motor current",
    )
    voltage_axis.axhline(0.0, color="black", linewidth=0.5)
    voltage_axis.set_ylabel("voltage (V)", color="tab:blue")
    current_axis.set_ylabel("current (A)", color="tab:red")
    voltage_axis.set_xlabel("simulation time (s)")
    voltage_axis.legend(loc="upper left")
    current_axis.legend(loc="upper right")
    figure.tight_layout()
    return figure
