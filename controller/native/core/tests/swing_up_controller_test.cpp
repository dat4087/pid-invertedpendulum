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
    for (int tick = 0; tick < 20; ++tick) {
        action = controller.step(state(0.0, 0.0, 0.0, 0.0), 0.005);
        assert(std::abs(action.duty) <= 0.20);
    }
    assert(controller.mode() == ControllerMode::swing_up);
    assert(!controller.aborted());
}

} // namespace

/// Run native hybrid-controller tests without a target-side test framework.
int main()
{
    test_capture_aware_energy_shaping_and_speed_abort();
    test_hybrid_capture_dwell_and_balance_handoff();
    test_hybrid_capture_loss_and_invalid_rate_fail_closed();
    test_nominal_hybrid_shadow_profile_starts_without_authority_assumptions();
    test_first_powered_profile_has_reviewed_swing_authority();
    return 0;
}
