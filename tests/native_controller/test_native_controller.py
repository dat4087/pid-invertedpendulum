"""Parity and simulator-integration tests for host native-controller bindings."""

import math

from pidpendulum.contracts import BridgeMode, EstimatedState, Validity
from pidpendulum.native_controller import (
    NativeDisabledController,
    NativeManualController,
)
from pidpendulum.simulator.backend import SimBackend
from pidpendulum.simulator.runner import SimulationConfig, run_simulation

COMPLETE_STATE = (
    Validity.ARM_POSITION
    | Validity.PENDULUM_POSITION
    | Validity.ARM_VELOCITY
    | Validity.PENDULUM_VELOCITY
)


def _state():
    """Return a nontrivial state proving all contract fields cross the binding."""
    return EstimatedState(
        validity=COMPLETE_STATE,
        sequence=7,
        timestamp_ns=35_000_000,
        arm_position_rad=0.1,
        pendulum_position_rad=math.pi,
        arm_velocity_rad_s=-0.2,
        pendulum_velocity_rad_s=0.3,
    )


def test_native_disabled_controller_is_safe_and_simulator_compatible():
    """Prove Python simulation calls native C++ without a duplicate control law."""
    controller = NativeDisabledController()
    assert controller.step(_state(), 0.005).bridge_mode is BridgeMode.STANDBY

    result = run_simulation(
        SimBackend(),
        controller=controller,
        config=SimulationConfig(duration_s=0.01),
    )
    assert result.controller_id == "native-disabled-v1"
    assert all(
        record.applied_action.bridge_mode is BridgeMode.STANDBY
        for record in result.records
    )


def test_native_manual_controller_matches_native_reset_and_time_semantics():
    """Protect fixed manual vectors shared with the native runtime unit test."""
    controller = NativeManualController(duty=-0.3, enabled=True)
    requested = controller.step(_state(), 0.005)
    assert requested.bridge_mode is BridgeMode.DRIVE
    assert requested.duty == -0.3

    # The native class rejects invalid timing before any safety/limiter stage.
    assert controller.step(_state(), 0.0).bridge_mode is BridgeMode.STANDBY
    controller.reset()
    assert controller.step(_state(), 0.005).bridge_mode is BridgeMode.STANDBY
