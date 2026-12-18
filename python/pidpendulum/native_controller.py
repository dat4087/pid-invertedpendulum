"""Adapters that run deployable C++ controllers inside Python simulation.

This module deliberately contains no control equations. It converts the shared
Python contracts at the host-only pybind11 boundary and returns the same
``Action`` type used by the simulator. The BeagleBone runtime calls these C++
controllers directly and never embeds Python in its real-time process.
"""

from pidpendulum.contracts import Action, BridgeMode

try:
    import _pidpendulum_native_controller as _native
except ImportError as error:  # pragma: no cover - exercised outside host builds
    raise ImportError(
        "native controller binding is unavailable; run `pixi run build-host`"
    ) from error


def _step_native(controller, state, dt_s):
    """Convert one Python state to primitives and reconstruct its native action."""
    values = controller.step(
        state.schema_version,
        int(state.validity),
        int(state.faults),
        state.sequence,
        state.timestamp_ns,
        state.arm_position_rad,
        state.pendulum_position_rad,
        state.arm_velocity_rad_s,
        state.pendulum_velocity_rad_s,
        dt_s,
    )
    return Action(values[0], BridgeMode(values[1]), values[2], values[3])


class NativeDisabledController:
    """Python simulator adapter for the native always-STANDBY controller."""

    controller_id = "native-disabled-v1"

    def __init__(self):
        """Construct the allocation-owning host wrapper outside simulation steps."""
        self._controller = _native.DisabledController()

    def reset(self):
        """Reset native controller state before a simulation or replay begins."""
        self._controller.reset()

    def step(self, state, dt_s):
        """Evaluate the native disabled controller for one simulator release."""
        return _step_native(self._controller, state, dt_s)


class NativeManualController:
    """Python simulator adapter for bounded-test native manual intent.

    This controller itself does not clamp duty. Production composition passes
    its request through the native safety supervisor and output limiter before
    backend application. Simulator callers must not mistake it for independent
    motor authorization.
    """

    controller_id = "native-manual-v1"

    def __init__(self, duty=0.0, enabled=False):
        """Create native state and set the initial unclamped manual request."""
        self._controller = _native.ManualController()
        self.set_request(duty, enabled)

    def set_request(self, duty, enabled):
        """Store intent without bypassing downstream native safety or limiting."""
        self._controller.set_request(duty, enabled)

    def reset(self):
        """Erase native enable state and duty so later reuse begins in STANDBY."""
        self._controller.reset()

    def step(self, state, dt_s):
        """Evaluate one native manual-controller release in the simulator."""
        return _step_native(self._controller, state, dt_s)
