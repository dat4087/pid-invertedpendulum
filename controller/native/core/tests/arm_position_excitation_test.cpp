#include <pidpendulum/arm_position_excitation.hpp>

#include <cassert>
#include <cmath>

namespace {

/// Construct the minimal valid arm state consumed by the excitation controller.
pidpendulum::EstimatedState arm_state(const double position,
                                      const double velocity)
{
    pidpendulum::EstimatedState state {};
    state.validity = pidpendulum::Validity::arm_position |
                     pidpendulum::Validity::arm_velocity;
    state.arm_position_rad = position;
    state.arm_velocity_rad_s = velocity;
    return state;
}

/// Verify continuous phase transitions and exact return-reference generation.
void test_reference_moves_out_returns_and_holds()
{
    pidpendulum::ArmPositionExcitationConfig config {};
    config.excursion_rad = 0.2;
    config.outbound_duration_s = 0.02;
    config.return_duration_s = 0.02;
    config.maximum_duty_rate_per_s = 100.0;
    pidpendulum::ArmPositionExcitationController controller(config);

    // The first sample captures the arbitrary encoder-relative arm reference.
    controller.step(arm_state(1.0, 0.0), 0.005);
    assert(std::abs(controller.reference_rad() - 1.0) < 1.0e-12);
    assert(controller.phase() == pidpendulum::ArmExcitationPhase::outbound);

    // Advance past the outbound boundary without pretending the plant follows;
    // an enlarged tracking bound keeps this unit test focused on the reference.
    config.maximum_position_error_rad = 1.0;
    pidpendulum::ArmPositionExcitationController reference_controller(config);
    for (int tick = 0; tick < 6; ++tick) {
        reference_controller.step(arm_state(1.0, 0.0), 0.005);
    }
    assert(reference_controller.phase() ==
           pidpendulum::ArmExcitationPhase::returning);
    for (int tick = 0; tick < 5; ++tick) {
        reference_controller.step(arm_state(1.0, 0.0), 0.005);
    }
    assert(reference_controller.phase() ==
           pidpendulum::ArmExcitationPhase::holding);
    assert(std::abs(reference_controller.target_position_rad() - 1.0) <
           1.0e-12);
    assert(reference_controller.target_velocity_rad_s() == 0.0);
}

/// Require controller-local magnitude and per-release duty-change limits.
void test_duty_and_slew_remain_locally_bounded()
{
    pidpendulum::ArmPositionExcitationConfig config {};
    config.maximum_duty = 0.10;
    config.maximum_duty_rate_per_s = 0.5;
    config.maximum_position_error_rad = 1.0;
    pidpendulum::ArmPositionExcitationController controller(config);
    double prior = 0.0;
    for (int tick = 0; tick < 100; ++tick) {
        const auto action = controller.step(arm_state(0.0, 0.0), 0.005);
        if (tick == 0) {
            assert(action.bridge_mode == pidpendulum::BridgeMode::standby);
        } else {
            assert(action.bridge_mode == pidpendulum::BridgeMode::drive);
        }
        assert(std::abs(action.duty) <= 0.10 + 1.0e-12);
        assert(std::abs(action.duty - prior) <= 0.0025 + 1.0e-12);
        prior = action.duty;
    }
}

/// Require malformed timing and excessive tracking error to latch STANDBY.
void test_invalid_timing_and_tracking_error_latch_abort()
{
    pidpendulum::ArmPositionExcitationController timing_controller({});
    const auto timing_action =
        timing_controller.step(arm_state(0.0, 0.0), 0.010);
    assert(timing_action.bridge_mode == pidpendulum::BridgeMode::standby);
    assert(timing_controller.aborted());

    pidpendulum::ArmPositionExcitationConfig config {};
    config.maximum_position_error_rad = 0.01;
    pidpendulum::ArmPositionExcitationController tracking_controller(config);
    tracking_controller.step(arm_state(0.0, 0.0), 0.005);
    const auto tracking_action =
        tracking_controller.step(arm_state(0.1, 0.0), 0.005);
    assert(tracking_action.bridge_mode == pidpendulum::BridgeMode::standby);
    assert(tracking_controller.phase() ==
           pidpendulum::ArmExcitationPhase::aborted);
}

} // namespace

/// Run fixed allocation-free excitation controller contract vectors.
int main()
{
    test_reference_moves_out_returns_and_holds();
    test_duty_and_slew_remain_locally_bounded();
    test_invalid_timing_and_tracking_error_latch_abort();
    return 0;
}
