#include <pidpendulum/characterization_recipe.hpp>

#include <cassert>
#include <cmath>
#include <fstream>
#include <string>

namespace {

using namespace pidpendulum;

/// Return whether one fail-closed admission cause is present in a denial mask.
bool denied_for(const ConnectedTestDenial denial,
                const ConnectedTestDenial cause)
{
    return (static_cast<std::uint32_t>(denial) &
            static_cast<std::uint32_t>(cause)) != 0U;
}

// The committed recipe is both the operator-reviewed authority envelope and
// the input deployed to Blue, so every safety-critical field is asserted here.
void test_committed_recipe_loads(const char* path)
{
    MotorCharacterizationRecipe recipe;
    assert(load_motor_characterization_recipe(path, recipe));
    assert(recipe.recipe_id == "m1-initial-scope-v1");
    assert(recipe.motor_channel == 1);
    assert(std::abs(recipe.duty - 0.05) < 1.0e-12);
    assert(recipe.duration_ms == 100);
    assert(recipe.maximum_duty == 0.05);
    assert(recipe.maximum_duty_slew_per_s == 10.0);
    assert(recipe.minimum_battery_voltage_v == 6.5);
    assert(recipe.maximum_battery_voltage_v == 8.5);
    assert(recipe.terminal_bridge_mode == BridgeMode::standby);
    assert(recipe.cooldown_ms == 5000);
}

// The candidate is parseable for simulation/review, but connected admission is
// a separate decision requiring every independent physical protection layer.
void test_connected_candidate_requires_complete_verified_evidence(const char* path)
{
    MotorCharacterizationRecipe recipe;
    assert(load_motor_characterization_recipe(path, recipe));
    assert(recipe.recipe_id == "m1-first-connected-candidate-v1");
    assert(admits_attended_connected_recipe(recipe));
    ConnectedTestSafetyEvidence evidence {};
    const auto all_missing = evaluate_connected_test_admission(recipe, evidence);
    assert(all_missing != ConnectedTestDenial::none);

    evidence.mechanism_restrained = true;
    evidence.estop_accessible = true;
    evidence.fuse_rating_a = 1.0;
    evidence.current_measurement_installed = true;
    evidence.current_measurement_range_a = 10.0;
    evidence.watchdog_disconnect_tested = true;
    evidence.watchdog_timeout_ms = 250;
    evidence.watchdog_target = IndependentDisconnectTarget::motor_power;
    assert(evaluate_connected_test_admission(recipe, evidence) ==
           ConnectedTestDenial::none);

    // A watchdog that exists only in software or has no measured physical
    // target must not be accepted as equivalent to independent disconnection.
    evidence.watchdog_target = IndependentDisconnectTarget::none;
    assert(evaluate_connected_test_admission(recipe, evidence) !=
           ConnectedTestDenial::none);
    evidence.watchdog_target = IndependentDisconnectTarget::driver_standby;
    evidence.watchdog_timeout_ms = 251;
    assert(denied_for(evaluate_connected_test_admission(recipe, evidence),
                      ConnectedTestDenial::independent_watchdog));

    evidence.watchdog_timeout_ms = 100;
    evidence.mechanism_restrained = false;
    assert(denied_for(evaluate_connected_test_admission(recipe, evidence),
                      ConnectedTestDenial::mechanism));
    evidence.mechanism_restrained = true;
    evidence.estop_accessible = false;
    assert(denied_for(evaluate_connected_test_admission(recipe, evidence),
                      ConnectedTestDenial::estop));
    evidence.estop_accessible = true;
    evidence.fuse_rating_a = 3.0;
    assert(denied_for(evaluate_connected_test_admission(recipe, evidence),
                      ConnectedTestDenial::fuse));
    evidence.fuse_rating_a = 0.5;
    evidence.current_measurement_range_a = 0.2;
    assert(denied_for(evaluate_connected_test_admission(recipe, evidence),
                      ConnectedTestDenial::current_measurement));
}

// The already validated 5%/100 ms scope recipe must remain categorically above
// the connected-test envelope even if every physical-evidence field is true.
void test_scope_recipe_is_denied_for_connected_operation(const char* path)
{
    MotorCharacterizationRecipe recipe;
    assert(load_motor_characterization_recipe(path, recipe));
    ConnectedTestSafetyEvidence evidence {};
    evidence.mechanism_restrained = true;
    evidence.estop_accessible = true;
    evidence.fuse_rating_a = 0.5;
    evidence.current_measurement_installed = true;
    evidence.current_measurement_range_a = 10.0;
    evidence.watchdog_disconnect_tested = true;
    evidence.watchdog_timeout_ms = 100;
    evidence.watchdog_target = IndependentDisconnectTarget::motor_power;
    const auto denial = evaluate_connected_test_admission(recipe, evidence);
    assert(denied_for(denial, ConnectedTestDenial::recipe_authority));
    assert(!admits_attended_connected_recipe(recipe));
}

// Escalation to the second pulse is authorized only by its own exact recipe;
// this prevents command-line values or a similarly named file from expanding
// the short attended exception.
void test_second_attended_pulse_is_exactly_bounded(const char* path)
{
    MotorCharacterizationRecipe recipe;
    assert(load_motor_characterization_recipe(path, recipe));
    assert(recipe.recipe_id == "m1-connected-step2-v1");
    assert(recipe.duty == 0.05);
    assert(recipe.duration_ms == 100);
    assert(recipe.maximum_abs_arm_speed_rad_s == 1.0);
    assert(recipe.cooldown_ms == 10'000);
    assert(admits_attended_connected_recipe(recipe));

    recipe.duration_ms = 101;
    assert(!admits_attended_connected_recipe(recipe));
}

// The motion-confirmation step is tied to the empirically observed 1.2 V
// breakaway point and remains a single quarter-second pulse.
void test_motion_pulse_is_exactly_bounded(const char* path)
{
    MotorCharacterizationRecipe recipe;
    assert(load_motor_characterization_recipe(path, recipe));
    assert(recipe.recipe_id == "m1-connected-step3-v1");
    assert(recipe.duty == 0.15);
    assert(recipe.duration_ms == 250);
    assert(recipe.maximum_abs_arm_speed_rad_s == 2.0);
    assert(admits_attended_connected_recipe(recipe));

    recipe.maximum_duty = 0.16;
    assert(!admits_attended_connected_recipe(recipe));
}

// Reverse confirmation must match the successful motion pulse in every field
// except duty sign, ensuring this polarity check adds no energy or authority.
void test_reverse_pulse_is_exactly_bounded(const char* path)
{
    MotorCharacterizationRecipe recipe;
    assert(load_motor_characterization_recipe(path, recipe));
    assert(recipe.recipe_id == "m1-connected-reverse-v1");
    assert(recipe.duty == -0.15);
    assert(recipe.duration_ms == 250);
    assert(recipe.maximum_duty == 0.15);
    assert(recipe.maximum_abs_arm_speed_rad_s == 2.0);
    assert(admits_attended_connected_recipe(recipe));

    recipe.duty = -0.151;
    assert(!admits_attended_connected_recipe(recipe));
}

// Every sweep point remains an individually named, exact, nonrepeating pulse.
// A recipe cannot increase its authority merely by retaining an allowed ID.
void test_sweep_pulses_are_exactly_bounded(char* paths[])
{
    const double expected_duties[] = {0.20, -0.20, 0.25, -0.25};
    for (int index = 0; index < 4; ++index) {
        MotorCharacterizationRecipe recipe;
        assert(load_motor_characterization_recipe(paths[index], recipe));
        assert(recipe.duty == expected_duties[index]);
        assert(recipe.duration_ms == 250);
        assert(recipe.maximum_duty == std::abs(expected_duties[index]));
        assert(recipe.maximum_abs_arm_speed_rad_s == 5.0);
        assert(admits_attended_connected_recipe(recipe));

        recipe.duration_ms = 251;
        assert(!admits_attended_connected_recipe(recipe));
    }
}

// A duplicate authority field must fail rather than relying on first- or
// last-value YAML behavior that could differ between host and target readers.
void test_duplicate_field_is_rejected(const char* valid_path)
{
    const std::string path = "/tmp/pidpendulum-recipe-duplicate.yaml";
    std::ifstream input(valid_path);
    std::ofstream output(path);
    output << input.rdbuf() << "duty: 0.01\n";
    output.close();
    MotorCharacterizationRecipe recipe;
    assert(!load_motor_characterization_recipe(path, recipe));
    std::remove(path.c_str());
}

} // namespace

/// Exercise the strict native parser against the maintained deployment input.
int main(int argc, char* argv[])
{
    assert(argc == 10);
    test_committed_recipe_loads(argv[1]);
    test_connected_candidate_requires_complete_verified_evidence(argv[2]);
    test_scope_recipe_is_denied_for_connected_operation(argv[1]);
    test_second_attended_pulse_is_exactly_bounded(argv[3]);
    test_motion_pulse_is_exactly_bounded(argv[4]);
    test_reverse_pulse_is_exactly_bounded(argv[5]);
    test_sweep_pulses_are_exactly_bounded(&argv[6]);
    test_duplicate_field_is_rejected(argv[1]);
    return 0;
}
