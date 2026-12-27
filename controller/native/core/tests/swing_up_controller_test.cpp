#include <pidpendulum/swing_up_controller.hpp>
#include <pidpendulum/hybrid_controller_profiles.hpp>

// Allocation-free energy shaping and hybrid transition contract tests.

#include <cassert>
#include <cmath>

namespace {

using namespace pidpendulum;

/// Supply a finite four-state estimate with every hybrid validity bit present.
EstimatedState state(const double arm_position, const double pendulum_position,
                     const double arm_rate, const double pendulum_rate,
                     const std::int64_t timestamp_ns = 0)
{
    EstimatedState result {};
    result.validity = Validity::arm_position | Validity::pendulum_position |
                      Validity::arm_velocity | Validity::pendulum_velocity;
    result.arm_position_rad = arm_position;
    result.pendulum_position_rad = pendulum_position;
    result.arm_velocity_rad_s = arm_rate;
    result.pendulum_velocity_rad_s = pendulum_rate;
    result.timestamp_ns = timestamp_ns;
    return result;
}

/// Return a numerically tame valid observer design for transition-unit tests.
ObserverLqrBalanceConfig balance_config()
{
    ObserverLqrBalanceConfig config {};
    config.discrete_a = {
        1.0, 0.0, 0.005, 0.0,
        0.0, 1.0, 0.0, 0.005,
        0.0, 0.0, 1.0, 0.0,
        0.0, 0.0, 0.0, 1.0,
    };
    config.discrete_b_voltage = {0.0, 0.0, 0.0, 0.0};
    config.correction_gain = {0.0, 0.0, 0.0, 0.0,
                              0.0, 0.0, 0.0, 0.0};
    config.gain_voltage = {0.0, 1.0, 0.0, 0.0};
    return config;
}

// Signed energy feedback must slew from zero and reverse its pumping sign with
// alpha_dot*cos(alpha), while the exact speed bound is sticky and fail-safe.
void test_capture_aware_energy_shaping_and_speed_abort()
{
    CaptureAwareSwingUpConfig config {};
    config.energy_gain = 5.0;
    config.arm_position_gain = 0.0;
    config.arm_velocity_gain = 0.0;
    config.maximum_duty = 0.4;
    config.maximum_duty_rate_per_s = 10.0;
    config.startup_duty = 0.08;
    config.startup_rate_threshold_rad_s = 0.03;
    CaptureAwareSwingUpController controller(config);

    const Action startup = controller.step(state(0.0, 0.0, 0.0, 0.0), 0.005);
    assert(startup.bridge_mode == BridgeMode::drive);
    assert(std::abs(startup.duty - 0.05) < 1e-12);

    controller.reset();
    const Action positive_rate =
        controller.step(state(0.0, 0.0, 0.0, 1.0), 0.005);
    assert(positive_rate.duty < 0.0);
    controller.reset();
    const Action negative_rate =
        controller.step(state(0.0, 0.0, 0.0, -1.0), 0.005);
    assert(negative_rate.duty > 0.0);

    const Action overspeed = controller.step(
        state(0.0, 0.0, 0.0, -config.maximum_pendulum_velocity_rad_s),
        0.005);
    assert(overspeed.bridge_mode == BridgeMode::standby);
    assert(controller.aborted());
    assert(controller.step(state(0.0, 0.0, 0.0, 0.0), 0.005).bridge_mode ==
           BridgeMode::standby);
}

// Three qualified releases must create CAPTURE on the first two and BALANCE on
// the third, preserving timestamps and never skipping the zero-command dwell.
void test_hybrid_capture_dwell_and_balance_handoff()
{
    SwingUpBalanceController controller({}, balance_config(), {});
    constexpr double pi = 3.14159265358979323846;

    Action action = controller.step(state(0.0, pi, 0.0, 0.0, 10), 0.005);
    assert(action.bridge_mode == BridgeMode::standby);
    assert(controller.mode() == ControllerMode::capture);
    assert(controller.first_capture_timestamp_ns() == 10);

    action = controller.step(state(0.0, pi, 0.0, 0.0, 20), 0.005);
    assert(action.bridge_mode == BridgeMode::standby);
    assert(controller.mode() == ControllerMode::capture);

    action = controller.step(state(0.0, pi, 0.0, 0.0, 30), 0.005);
    assert(action.bridge_mode == BridgeMode::drive);
    assert(controller.mode() == ControllerMode::balance);
    assert(controller.balance_entry_timestamp_ns() == 30);
    assert(!controller.aborted());
}

// Leaving the wider capture boundary returns to a freshly reset swing-up child;
// an invalid rate during CAPTURE instead enters sticky FAULT.
void test_hybrid_capture_loss_and_invalid_rate_fail_closed()
{
    SwingUpBalanceController controller({}, balance_config(), {});
    constexpr double pi = 3.14159265358979323846;
    assert(controller.step(state(0.0, pi, 0.0, 0.0), 0.005).bridge_mode ==
           BridgeMode::standby);
    const Action resumed = controller.step(state(0.0, 0.0, 0.0, 0.0), 0.005);
    assert(controller.mode() == ControllerMode::swing_up);
    assert(resumed.bridge_mode == BridgeMode::drive);

    controller.reset();
    controller.step(state(0.0, pi, 0.0, 0.0), 0.005);
    EstimatedState invalid_rate = state(0.0, pi, 0.0, 0.0);
    invalid_rate.validity =
        Validity::arm_position | Validity::pendulum_position;
    assert(controller.step(invalid_rate, 0.005).bridge_mode ==
           BridgeMode::standby);
    assert(controller.mode() == ControllerMode::fault);
    assert(controller.aborted());
}

// A broad local brake must not reverse a below-target trajectory short of
// upright. Kinetic energy above the same target admits the otherwise identical
// angle/rate state without weakening the narrow LQR handoff dwell.
void test_capture_brake_requires_configured_minimum_energy()
{
    SwingUpBalanceConfig hybrid {};
    hybrid.capture_brake_entry_angle_rad = 0.35;
    hybrid.capture_brake_entry_pendulum_rate_rad_s = 10.0;
    hybrid.capture_brake_entry_arm_rate_rad_s = 6.0;
    hybrid.capture_brake_exit_angle_rad = 1.4;
    hybrid.capture_brake_exit_pendulum_rate_rad_s = 16.0;
    hybrid.capture_brake_exit_arm_rate_rad_s = 9.0;
    hybrid.capture_brake_gain = 0.005;
    hybrid.capture_brake_maximum_duty = 0.2;
    hybrid.capture_brake_maximum_duty_rate_per_s = 20.0;
    hybrid.capture_brake_minimum_energy_scale = 1.0;
    SwingUpBalanceController controller({}, balance_config(), hybrid);
    constexpr double pi = 3.14159265358979323846;

    controller.step(state(0.0, pi - 0.3, 0.0, 0.0), 0.005);
    assert(controller.mode() == ControllerMode::swing_up);
    controller.step(state(0.0, pi - 0.3, 0.0, 4.0), 0.005);
    assert(controller.mode() == ControllerMode::capture);
}

// Passive capture must remain latched after leaving the broad upright angle
// window, command a true electrical coast, and resume swing-up only when its
// explicit timeout expires. This is the behavior needed to remove energy from
// the measured repeated-loop pattern without replenishing it on each turn.
void test_capture_coast_latches_across_angle_exit_until_timeout()
{
    SwingUpBalanceConfig hybrid {};
    hybrid.capture_brake_entry_angle_rad = 0.35;
    hybrid.capture_brake_entry_pendulum_rate_rad_s = 10.0;
    hybrid.capture_brake_entry_arm_rate_rad_s = 6.0;
    hybrid.capture_brake_exit_angle_rad = 1.4;
    hybrid.capture_brake_exit_pendulum_rate_rad_s = 16.0;
    hybrid.capture_brake_exit_arm_rate_rad_s = 9.0;
    hybrid.capture_brake_gain = 0.005;
    hybrid.capture_brake_maximum_duty = 0.2;
    hybrid.capture_brake_maximum_duty_rate_per_s = 20.0;
    hybrid.capture_brake_minimum_energy_scale = 1.0;
    hybrid.capture_coast_enabled = true;
    hybrid.capture_coast_timeout_s = 0.015;
    hybrid.capture_coast_maximum_pendulum_rate_rad_s = 35.0;
    hybrid.capture_coast_maximum_arm_rate_rad_s = 15.0;
    SwingUpBalanceController controller({}, balance_config(), hybrid);
    constexpr double pi = 3.14159265358979323846;

    Action action = controller.step(state(0.0, pi - 0.3, 0.0, 4.0), 0.005);
    assert(controller.mode() == ControllerMode::capture);
    assert(action.bridge_mode == BridgeMode::coast);

    // Downward is far outside the former 80-degree exit, but coast remains
    // latched and does not invoke the energy-shaping child on this rotation.
    action = controller.step(state(0.0, 0.0, 0.0, 0.0), 0.005);
    assert(controller.mode() == ControllerMode::capture);
    assert(action.bridge_mode == BridgeMode::coast);
    action = controller.step(state(0.0, 0.0, 0.0, 0.0), 0.005);
    assert(controller.mode() == ControllerMode::capture);
    assert(action.bridge_mode == BridgeMode::coast);

    action = controller.step(state(0.0, 0.0, 0.0, 0.0), 0.005);
    assert(controller.mode() == ControllerMode::swing_up);
    assert(action.bridge_mode == BridgeMode::drive);

    controller.reset();
    controller.step(state(0.0, pi - 0.3, 0.0, 4.0), 0.005);
    action = controller.step(state(0.0, 0.0, 0.0, 16.1), 0.005);
    assert(controller.mode() == ControllerMode::capture);
    assert(action.bridge_mode == BridgeMode::coast);
    action = controller.step(state(0.0, 0.0, 0.0, 35.1), 0.005);
    assert(controller.mode() == ControllerMode::fault);
    assert(action.bridge_mode == BridgeMode::standby);
}

// The deployment shadow profile must remain constructible and begin with the
// nominal 10 duty/s slew applied to its versioned 0.06 startup request.
void test_nominal_hybrid_shadow_profile_starts_without_authority_assumptions()
{
    SwingUpBalanceController controller = nominal_hybrid_shadow_controller();
    const Action action = controller.step(state(0.0, 0.0, 0.0, 0.0), 0.005);
    assert(controller.mode() == ControllerMode::swing_up);
    assert(action.bridge_mode == BridgeMode::drive);
    assert(std::abs(action.duty - 0.05) < 1e-12);
    assert(!controller.aborted());
}

// The first powered profile changes only swing-up authority; its 10 duty/s
// slew still produces 0.05 on the first 5 ms release and never exceeds 0.20.
void test_first_powered_profile_has_reviewed_swing_authority()
{
    SwingUpBalanceController controller = first_powered_hybrid_controller();
    Action action = controller.step(state(0.0, 0.0, 0.0, 0.0), 0.005);
    assert(std::abs(action.duty - 0.05) < 1e-12);
    for (int tick = 0; tick < 8; ++tick) {
        action = controller.step(state(0.0, 0.0, 0.0, 0.0), 0.005);
        assert(std::abs(action.duty) <= 0.20);
    }
    assert(controller.mode() == ControllerMode::swing_up);
    assert(!controller.aborted());
}

// The v2 candidate slews through 5% and 10% to its measured 12% breakaway
// request, and retains the reviewed 40% physical envelope thereafter.
void test_effective_v2_profile_has_reviewed_authority()
{
    SwingUpBalanceController controller =
        powered_hybrid_effective_v2_controller();
    Action action = controller.step(state(0.0, 0.0, 0.0, 0.0), 0.005);
    assert(std::abs(action.duty - 0.05) < 1e-12);
    action = controller.step(state(0.0, 0.0, 0.0, 0.0), 0.005);
    assert(std::abs(action.duty - 0.10) < 1e-12);
    action = controller.step(state(0.0, 0.0, 0.0, 0.0), 0.005);
    assert(std::abs(action.duty - 0.12) < 1e-12);
    for (int tick = 0; tick < 20; ++tick) {
        action = controller.step(state(0.0, 0.0, 0.0, 0.0), 0.005);
        assert(std::abs(action.duty) <= 0.40);
    }
    assert(!controller.aborted());
    action = controller.step(state(0.0, 0.0, 0.0, 30.0), 0.005);
    assert(action.bridge_mode == BridgeMode::drive);
    assert(!controller.aborted());
    action = controller.step(state(0.0, 0.0, 0.0, 35.1), 0.005);
    assert(action.bridge_mode == BridgeMode::standby);
    assert(controller.aborted());
}

// The energy-gated physical profile still requires three coherent releases.
// CAPTURE may brake, but one eligible sample cannot grant observer/LQR authority.
void test_effective_v2_profile_uses_qualified_rate_with_capture_dwell()
{
    SwingUpBalanceController controller =
        powered_hybrid_effective_v2_controller();
    const EstimatedState too_fast = state(0.0, std::acos(-1.0), 0.1, 4.0);
    for (int tick = 0; tick < 3; ++tick) {
        controller.step(too_fast, 0.005);
    }
    assert(controller.mode() == ControllerMode::capture);
    controller.reset();
    const EstimatedState eligible =
        state(0.0, std::acos(-1.0) + 0.23, 0.1, -3.4);
    Action action = controller.step(eligible, 0.005);
    assert(controller.mode() == ControllerMode::capture);
    assert(action.bridge_mode == BridgeMode::coast);
    action = controller.step(eligible, 0.005);
    assert(controller.mode() == ControllerMode::capture);
    assert(action.bridge_mode == BridgeMode::coast);
    controller.step(eligible, 0.005);
    assert(controller.mode() == ControllerMode::balance);
    assert(!controller.aborted());

    controller.reset();
    const EstimatedState too_late =
        state(0.0, std::acos(-1.0) + 0.04, -0.2, -2.9);
    for (int tick = 0; tick < 4; ++tick) {
        action = controller.step(too_late, 0.005);
        assert(action.bridge_mode == BridgeMode::coast);
    }
    assert(controller.mode() == ControllerMode::capture);
}

// Protect the rate-aware slice's retained 40% balance authority and 20 duty/s
// slew. Better handoff initialization removes the need for a higher cap.
void test_effective_v2_profile_retains_reviewed_balance_authority()
{
    SwingUpBalanceController controller =
        powered_hybrid_effective_v2_controller();
    const double pi = std::acos(-1.0);
    const EstimatedState eligible = state(0.0, pi + 0.23, 0.1, -3.4);
    controller.step(eligible, 0.005);
    controller.step(eligible, 0.005);
    controller.step(eligible, 0.005);
    assert(controller.mode() == ControllerMode::balance);

    double peak_duty = 0.0;
    for (int tick = 0; tick < 12; ++tick) {
        const Action action =
            controller.step(state(0.0, pi + 0.20, 0.0, 0.0), 0.005);
        assert(action.bridge_mode == BridgeMode::drive);
        assert(std::abs(action.duty) <= 0.40);
        peak_duty = std::max(peak_duty, std::abs(action.duty));
    }
    assert(std::abs(peak_duty - 0.40) < 1e-12);
    assert(!controller.aborted());
}

// The dedicated identification variant shares all qualified swing and safety
// settings but must never transfer actuator authority to BALANCE.
void test_capture_identification_profile_holds_true_coast()
{
    SwingUpBalanceController controller =
        powered_hybrid_effective_v2_controller(true);
    const double pi = std::acos(-1.0);
    // At upright, -6.1 rad/s is approximately 1.10 times target energy and
    // matches the empirically natural first negative-direction condition.
    const EstimatedState eligible = state(0.0, pi, 0.1, -6.1);
    for (int tick = 0; tick < 20; ++tick) {
        const Action action = controller.step(eligible, 0.005);
        assert(controller.mode() == ControllerMode::capture);
        assert(action.bridge_mode == BridgeMode::coast);
    }
    for (int tick = 20; tick < 1'002; ++tick) {
        controller.step(eligible, 0.005);
    }
    assert(controller.mode() == ControllerMode::swing_up);
    assert(controller.identification_condition_index() == 1U);
    assert(!controller.aborted());
}

// Qualification accepts one empirically reachable negative release, records a
// full passive coast, and then remains electrically disconnected without
// advancing into the unqualified matrix or BALANCE.
void test_capture_identification_qualification_stops_after_first_condition()
{
    SwingUpBalanceController controller =
        powered_hybrid_effective_v2_controller(true, true);
    const double pi = std::acos(-1.0);
    assert(controller.identification_condition_index() == 0U);
    assert(controller.identification_target_direction() == -1);
    assert(std::abs(controller.identification_target_energy_scale() - 1.04) <
           1e-12);

    // A positive-going or substantially over-energy approach cannot release.
    controller.step(state(0.0, pi, 0.1, 5.9), 0.005);
    assert(controller.mode() == ControllerMode::swing_up);
    controller.step(state(0.0, pi, 0.1, -6.1), 0.005);
    assert(controller.mode() == ControllerMode::swing_up);

    const EstimatedState eligible = state(0.0, pi, 0.1, -3.87);
    controller.step(eligible, 0.005);
    assert(controller.mode() == ControllerMode::capture);
    for (int tick = 1; tick < 1'002; ++tick) {
        const Action action = controller.step(eligible, 0.005);
        assert(action.bridge_mode == BridgeMode::coast);
    }
    assert(controller.identification_complete());
    assert(controller.identification_condition_index() == 0U);
    assert(controller.mode() == ControllerMode::capture);
    assert(!controller.aborted());

    SwingUpBalanceController positive =
        powered_hybrid_effective_v2_controller(true, true, 1);
    assert(positive.identification_target_direction() == 1);
    positive.step(state(0.0, pi, 0.1, -3.87), 0.005);
    assert(positive.mode() == ControllerMode::swing_up);
    const Action positive_release =
        positive.step(state(0.0, pi, 0.1, 3.87), 0.005);
    assert(positive.mode() == ControllerMode::capture);
    assert(positive_release.bridge_mode == BridgeMode::coast);

    SwingUpBalanceController higher_energy =
        powered_hybrid_effective_v2_controller(true, true, -1, 1.10);
    assert(std::abs(higher_energy.identification_target_energy_scale() - 1.10) <
           1e-12);
    higher_energy.step(state(0.0, pi, 0.1, -3.87), 0.005);
    assert(higher_energy.mode() == ControllerMode::swing_up);
    const Action higher_release =
        higher_energy.step(state(0.0, pi, 0.1, -6.1), 0.005);
    assert(higher_energy.mode() == ControllerMode::capture);
    assert(higher_release.bridge_mode == BridgeMode::coast);
}

// Preserve the empirical physical mapping: a slightly negative upright error
// moving farther negative needs positive drive. Reflecting the whole pendulum
// coordinate incorrectly reversed rate feedback and requested negative drive.
void test_effective_v2_profile_separates_position_and_rate_polarity()
{
    SwingUpBalanceController controller =
        powered_hybrid_effective_v2_controller();
    const double pi = std::acos(-1.0);
    const EstimatedState measured_handoff =
        state(0.0, pi + 0.229, -0.33, -2.69);
    controller.step(measured_handoff, 0.005);
    controller.step(measured_handoff, 0.005);
    const Action action = controller.step(measured_handoff, 0.005);
    assert(controller.mode() == ControllerMode::balance);
    assert(action.bridge_mode == BridgeMode::drive);
    assert(action.duty < 0.0);
    assert(!controller.aborted());

    Action braking = action;
    for (int tick = 0; tick < 20; ++tick) {
        braking = controller.step(state(0.0, pi - 0.20, 0.5, -2.5), 0.005);
    }
    assert(braking.bridge_mode == BridgeMode::drive);
    assert(braking.duty > 0.35);

    SwingUpBalanceController opposite =
        powered_hybrid_effective_v2_controller();
    const EstimatedState opposite_handoff =
        state(0.0, pi - 0.229, 0.69, 2.55);
    opposite.step(opposite_handoff, 0.005);
    opposite.step(opposite_handoff, 0.005);
    Action reversal = opposite.step(opposite_handoff, 0.005);
    assert(reversal.duty > 0.0);
    for (int tick = 0; tick < 20; ++tick) {
        reversal = opposite.step(state(0.0, pi - 0.18, 0.0, 0.0), 0.005);
    }
    assert(reversal.bridge_mode == BridgeMode::drive);
    assert(reversal.duty > 0.0);
    assert(!opposite.aborted());
}

} // namespace

/// Run native hybrid-controller tests without a target-side test framework.
int main()
{
    test_capture_aware_energy_shaping_and_speed_abort();
    test_hybrid_capture_dwell_and_balance_handoff();
    test_hybrid_capture_loss_and_invalid_rate_fail_closed();
    test_capture_brake_requires_configured_minimum_energy();
    test_capture_coast_latches_across_angle_exit_until_timeout();
    test_nominal_hybrid_shadow_profile_starts_without_authority_assumptions();
    test_first_powered_profile_has_reviewed_swing_authority();
    test_effective_v2_profile_has_reviewed_authority();
    test_effective_v2_profile_uses_qualified_rate_with_capture_dwell();
    test_effective_v2_profile_retains_reviewed_balance_authority();
    test_capture_identification_profile_holds_true_coast();
    test_capture_identification_qualification_stops_after_first_condition();
    test_effective_v2_profile_separates_position_and_rate_polarity();
    return 0;
}
