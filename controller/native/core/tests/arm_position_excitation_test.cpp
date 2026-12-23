#include <pidpendulum/arm_position_excitation.hpp>
#include <pidpendulum/supervised_experiment_profiles.hpp>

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

/// Zero excursion is a deliberate arm-hold mode for manual pendulum release.
void test_zero_excursion_holds_captured_arm_reference()
{
    pidpendulum::ArmPositionExcitationConfig config {};
    config.excursion_rad = 0.0;
    config.outbound_duration_s = 0.005;
    config.return_duration_s = 0.005;
    pidpendulum::ArmPositionExcitationController controller(config);
    controller.step(arm_state(0.25, 0.0), 0.005);
    controller.step(arm_state(0.25, 0.0), 0.005);
    controller.step(arm_state(0.25, 0.0), 0.005);
    const auto hold = controller.step(arm_state(0.25, 0.0), 0.005);
    assert(controller.phase() == pidpendulum::ArmExcitationPhase::holding);
    assert(std::abs(controller.target_position_rad() - 0.25) < 1.0e-12);
    assert(std::abs(hold.duty) < 1.0e-12);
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

/// Apply a bounded starting boost, then remove and re-arm it from encoder motion.
void test_breakaway_boost_releases_and_rearms()
{
    pidpendulum::ArmPositionExcitationConfig config {};
    config.positive_breakaway_duty = 0.04;
    config.negative_breakaway_duty = 0.04;
    config.breakaway_activation_error_rad = 0.01;
    config.breakaway_release_motion_rad = 0.005;
    config.breakaway_rearm_stationary_s = 0.015;
    config.breakaway_stationary_velocity_rad_s = 0.02;
    config.maximum_duty = 0.05;
    config.maximum_duty_rate_per_s = 100.0;
    config.maximum_position_error_rad = 1.0;
    pidpendulum::ArmPositionExcitationController controller(config);
    controller.step(arm_state(0.0, 0.0), 0.005);
    const auto near = controller.step(arm_state(-0.005, 0.0), 0.005);
    assert(near.duty < 0.01);
    const auto far = controller.step(arm_state(-0.02, 0.0), 0.005);
    assert(far.duty >= 0.04);
    assert(far.duty <= 0.05);
    assert(controller.breakaway_active());

    // More than the configured travel proves breakaway. Feedback remains, but
    // the static-friction boost must not continue accelerating the moving arm.
    const auto moving = controller.step(arm_state(-0.014, 0.03), 0.005);
    assert(!controller.breakaway_active());
    assert(moving.duty < 0.04);

    // Continuing motion must not re-arm. Three stationary releases with the
    // same unresolved error reach the configured 15 ms re-arm interval.
    controller.step(arm_state(-0.014, 0.03), 0.005);
    assert(!controller.breakaway_active());
    controller.step(arm_state(-0.014, 0.0), 0.005);
    controller.step(arm_state(-0.014, 0.0), 0.005);
    assert(!controller.breakaway_active());
    const auto restarted = controller.step(arm_state(-0.014, 0.0), 0.005);
    assert(controller.breakaway_active());
    assert(restarted.duty >= 0.04);

    // Entering the quiet band clears direction memory. A later correction in
    // the opposite direction receives one new negative starting boost.
    controller.step(arm_state(-0.005, 0.0), 0.005);
    const auto reverse = controller.step(arm_state(0.02, 0.0), 0.005);
    assert(controller.breakaway_active());
    assert(reverse.duty <= -0.04);
}

/// Keep static-friction boost aligned with position despite opposing damping.
void test_breakaway_direction_ignores_opposing_velocity_prediction()
{
    pidpendulum::ArmPositionExcitationConfig config {};
    config.positive_breakaway_duty = 0.10;
    config.negative_breakaway_duty = 0.10;
    config.breakaway_activation_error_rad = 0.005;
    config.maximum_duty = 0.20;
    config.maximum_duty_rate_per_s = 100.0;
    config.maximum_position_error_rad = 1.0;
    config.maximum_arm_velocity_rad_s = 2.0;
    pidpendulum::ArmPositionExcitationController controller(config);
    controller.step(arm_state(0.0, 0.0), 0.005);

    // Positive position error requests forward breakaway, while the large
    // positive velocity makes the underlying PD request negative. The boost
    // direction must still be positive and overcome that damping term.
    const auto action = controller.step(arm_state(-0.02, 1.0), 0.005);
    assert(controller.breakaway_active());
    assert(action.duty > 0.10);
}

/// Freeze the authority and timing values linked into the first Blue run.
void test_first_supervised_motor_excursion_profile_is_conservative()
{
    const auto config = pidpendulum::first_supervised_motor_excursion();
    assert(std::abs(config.excursion_rad - 2.0 * std::acos(-1.0) / 180.0) <
           1.0e-12);
    assert(config.outbound_duration_s == 1.0);
    assert(config.return_duration_s == 1.0);
    assert(config.maximum_duty == 0.05);
    assert(config.maximum_duty_rate_per_s == 0.5);
    assert(config.maximum_arm_velocity_rad_s == 1.0);
    assert(config.positive_breakaway_duty == 0.04);
    assert(config.negative_breakaway_duty == 0.04);

    pidpendulum::ArmPositionExcitationController controller(config);
    double previous_duty = 0.0;
    for (int tick = 0; tick < 500; ++tick) {
        const auto action = controller.step(arm_state(0.0, 0.0), 0.005);
        assert(std::abs(action.duty) <= 0.05 + 1.0e-12);
        assert(std::abs(action.duty - previous_duty) <= 0.0025 + 1.0e-12);
        previous_duty = action.duty;
    }
}

/// Freeze the reviewed authority increase independently of the first profile.
void test_second_supervised_motor_excursion_uses_measured_breakaway_authority()
{
    const auto config = pidpendulum::second_supervised_motor_excursion();
    assert(config.excursion_rad ==
           pidpendulum::first_supervised_motor_excursion().excursion_rad);
    assert(config.maximum_duty == 0.125);
    assert(config.maximum_duty_rate_per_s == 0.5);
    assert(config.maximum_arm_velocity_rad_s == 1.0);
    assert(config.positive_breakaway_duty == 0.105);
    assert(config.negative_breakaway_duty == 0.105);
    assert(std::abs(config.breakaway_release_motion_rad -
                    4.0 * std::acos(-1.0) / 1080.0) < 1.0e-12);
}

/// Ensure v3 can attain, but not exceed, previously exercised motor authority.
void test_third_supervised_motor_excursion_can_reach_breakaway_authority()
{
    const auto config = pidpendulum::third_supervised_motor_excursion();
    assert(config.maximum_duty == 0.15);
    assert(config.maximum_duty_rate_per_s == 1.0);
    assert(config.maximum_arm_velocity_rad_s == 1.0);
    assert(config.positive_breakaway_duty == 0.125);
    assert(config.negative_breakaway_duty == 0.125);
}

/// Freeze v4 at the previously exercised 15% physical breakaway authority.
void test_fourth_supervised_motor_excursion_uses_full_bounded_boost()
{
    const auto config = pidpendulum::fourth_supervised_motor_excursion();
    assert(config.maximum_duty == 0.15);
    assert(config.maximum_duty_rate_per_s == 1.0);
    assert(config.maximum_arm_velocity_rad_s == 1.0);
    assert(config.positive_breakaway_duty == 0.15);
    assert(config.negative_breakaway_duty == 0.15);
    assert(config.breakaway_release_motion_rad ==
           pidpendulum::third_supervised_motor_excursion()
               .breakaway_release_motion_rad);
}

/// Freeze v5 at authority already characterized with the pendulum attached.
void test_fifth_supervised_motor_excursion_uses_characterized_20_percent()
{
    const auto config = pidpendulum::fifth_supervised_motor_excursion();
    assert(config.maximum_duty == 0.20);
    assert(config.maximum_duty_rate_per_s == 1.0);
    assert(config.maximum_arm_velocity_rad_s == 1.0);
    assert(config.positive_breakaway_duty == 0.20);
    assert(config.negative_breakaway_duty == 0.20);
    assert(config.breakaway_release_motion_rad ==
           pidpendulum::fourth_supervised_motor_excursion()
               .breakaway_release_motion_rad);
}

/// Require v7 to alter observation time without silently changing authority.
void test_seventh_supervised_motor_excursion_only_extends_hold()
{
    const auto prior = pidpendulum::sixth_supervised_motor_excursion();
    const auto extended = pidpendulum::seventh_supervised_motor_excursion();
    assert(extended.maximum_duty == prior.maximum_duty);
    assert(extended.maximum_duty_rate_per_s == prior.maximum_duty_rate_per_s);
    assert(extended.positive_breakaway_duty == prior.positive_breakaway_duty);
    assert(extended.negative_breakaway_duty == prior.negative_breakaway_duty);
    assert(pidpendulum::seventh_supervised_motor_excursion_stop_s == 3.5);
}

/// Freeze v8's encoder-resolution release and no-chatter quiet band.
void test_eighth_supervised_motor_excursion_tunes_one_count_behavior()
{
    const auto config = pidpendulum::eighth_supervised_motor_excursion();
    const double radians_per_count = 2.0 * std::acos(-1.0) / 1080.0;
    assert(std::abs(config.breakaway_release_motion_rad - radians_per_count) <
           1.0e-12);
    assert(config.breakaway_activation_error_rad > radians_per_count);
    assert(config.breakaway_activation_error_rad < 2.0 * radians_per_count);
    assert(config.maximum_duty == 0.20);
    assert(config.maximum_duty_rate_per_s == 1.0);
}

/// Freeze v9 as a larger target without changing qualified v7 authority.
void test_ninth_supervised_motor_excursion_only_increases_target()
{
    const auto prior = pidpendulum::seventh_supervised_motor_excursion();
    const auto coupled = pidpendulum::ninth_supervised_motor_excursion();
    assert(std::abs(coupled.excursion_rad -
                    2.5 * std::acos(-1.0) / 180.0) < 1.0e-12);
    assert(coupled.maximum_duty == prior.maximum_duty);
    assert(coupled.maximum_duty_rate_per_s == prior.maximum_duty_rate_per_s);
    assert(coupled.breakaway_release_motion_rad ==
           prior.breakaway_release_motion_rad);
    assert(coupled.breakaway_activation_error_rad ==
           prior.breakaway_activation_error_rad);
}

/// Accept only the eight reviewed signed compound-experiment targets.
void test_compound_excitation_profiles_are_strictly_allowlisted()
{
    const char* recipe_id = nullptr;
    pidpendulum::ArmPositionExcitationConfig config {};
    assert(pidpendulum::compound_excitation_profile("pos5", config, recipe_id));
    assert(std::abs(config.excursion_rad -
                    5.0 * std::acos(-1.0) / 180.0) < 1.0e-12);
    assert(std::string_view(recipe_id) ==
           "supervised-coupled-sweep-pos5-v3");
    assert(config.maximum_arm_velocity_rad_s == 5.0);
    assert(pidpendulum::compound_excitation_profile("neg2p5", config,
                                                    recipe_id));
    assert(std::abs(config.excursion_rad +
                    2.5 * std::acos(-1.0) / 180.0) < 1.0e-12);
    assert(!pidpendulum::compound_excitation_profile("pos6", config,
                                                     recipe_id));
}

} // namespace

/// Run fixed allocation-free excitation controller contract vectors.
int main()
{
    test_reference_moves_out_returns_and_holds();
    test_zero_excursion_holds_captured_arm_reference();
    test_duty_and_slew_remain_locally_bounded();
    test_invalid_timing_and_tracking_error_latch_abort();
    test_breakaway_boost_releases_and_rearms();
    test_breakaway_direction_ignores_opposing_velocity_prediction();
    test_first_supervised_motor_excursion_profile_is_conservative();
    test_second_supervised_motor_excursion_uses_measured_breakaway_authority();
    test_third_supervised_motor_excursion_can_reach_breakaway_authority();
    test_fourth_supervised_motor_excursion_uses_full_bounded_boost();
    test_fifth_supervised_motor_excursion_uses_characterized_20_percent();
    test_seventh_supervised_motor_excursion_only_extends_hold();
    test_eighth_supervised_motor_excursion_tunes_one_count_behavior();
    test_ninth_supervised_motor_excursion_only_increases_target();
    test_compound_excitation_profiles_are_strictly_allowlisted();
    return 0;
}
