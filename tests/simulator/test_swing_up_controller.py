"""Behavioral tests for the simulation-only energy swing-up controller."""

import math

import pytest
from pidpendulum.contracts import BridgeMode, EstimatedState, Validity
from pidpendulum.simulator.controllers import (
    CaptureAwareSwingUpController,
    EnergySwingUpController,
)


def _state(**changes):
    """Build a valid estimated state with concise per-test field overrides."""
    fields = {
        "validity": Validity.ARM_POSITION | Validity.PENDULUM_POSITION,
        **changes,
    }
    return EstimatedState(**fields)


def test_swing_up_energy_matches_downward_and_upright_reference_levels():
    """Protect angle convention and the energy target used to change modes."""
    controller = EnergySwingUpController()
    assert controller.pendulum_energy_j(_state()) == 0.0
    upright = controller.pendulum_energy_j(_state(pendulum_position_rad=math.pi))
    assert upright == pytest.approx(controller.target_energy_j)


def test_swing_up_pumping_sign_and_slew_limit_follow_documented_coordinates():
    """Ensure a moving pendulum requests the energy-adding torque direction."""
    controller = EnergySwingUpController(
        energy_gain=1.0,
        maximum_duty=0.25,
        maximum_duty_rate_per_s=2.0,
        startup_rate_threshold_rad_s=0.0,
    )
    action = controller.step(_state(pendulum_velocity_rad_s=1.0), 0.005)
    assert action.bridge_mode is BridgeMode.DRIVE
    assert action.duty == pytest.approx(-0.01)


def test_swing_up_capture_and_overspeed_are_safe_latched_terminal_states():
    """Prevent automatic retry, capture chatter, or drive beyond the speed limit."""
    controller = EnergySwingUpController()
    capture = _state(pendulum_position_rad=math.pi)
    assert controller.step(capture, 0.005).bridge_mode is BridgeMode.STANDBY
    assert controller.capture_ready
    assert controller.step(_state(), 0.005).bridge_mode is BridgeMode.STANDBY
    controller.reset()
    overspeed = _state(arm_velocity_rad_s=controller.maximum_arm_velocity_rad_s)
    assert controller.step(overspeed, 0.005).bridge_mode is BridgeMode.STANDBY
    assert controller.aborted
    controller.reset()
    pendulum_overspeed = _state(
        pendulum_velocity_rad_s=controller.maximum_pendulum_velocity_rad_s
    )
    assert controller.step(pendulum_overspeed, 0.005).bridge_mode is BridgeMode.STANDBY
    assert controller.aborted


def test_swing_up_does_not_abort_or_reject_capture_for_accumulated_arm_angle():
    """Protect the installed mechanism's unlimited arm-rotation topology."""
    controller = EnergySwingUpController()
    rotating = controller.step(_state(arm_position_rad=100.0), 0.005)
    assert rotating.bridge_mode is BridgeMode.DRIVE
    assert not controller.aborted
    controller.reset()
    capture = _state(arm_position_rad=100.0, pendulum_position_rad=math.pi)
    assert controller.step(capture, 0.005).bridge_mode is BridgeMode.STANDBY
    assert controller.capture_ready


def test_swing_up_latches_safe_output_after_estimator_position_invalidity():
    """Prevent continued energy pumping after dead-zone propagation times out."""
    controller = EnergySwingUpController()
    invalid = _state(validity=Validity.ARM_POSITION)
    assert controller.step(invalid, 0.005).bridge_mode is BridgeMode.STANDBY
    assert controller.aborted


def test_capture_aware_swing_up_leaves_capture_decision_to_mode_manager():
    """Keep energy shaping active at upright until the hybrid manager takes over."""
    controller = CaptureAwareSwingUpController(
        maximum_duty=0.4,
        startup_duty=0.08,
    )
    action = controller.step(_state(pendulum_position_rad=math.pi), 0.005)
    assert action.bridge_mode is BridgeMode.DRIVE
    assert action.duty > 0.0
    assert not controller.capture_ready
