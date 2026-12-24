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

// Generated contiguous-run files receive authority only when their exact ID,
// sign, magnitude, duration, and common bounds match the native matrix.
void test_system_id_matrix_is_exactly_bounded()
{
    struct Case {
        const char* condition;
        double duty;
        int duration_ms;
    };
    const Case cases[] = {
        {"d125-t250", 0.125, 250}, {"d150-t250", 0.15, 250},
        {"d200-t100", 0.20, 100}, {"d200-t250", 0.20, 250},
        {"d200-t500", 0.20, 500}, {"d250-t250", 0.25, 250},
        {"d250-t500", 0.25, 500}, {"d350-t100", 0.35, 100},
        {"d350-t250", 0.35, 250}, {"d500-t050", 0.50, 50},
        {"d500-t100", 0.50, 100}, {"d750-t025", 0.75, 25},
        {"d750-t050", 0.75, 50},
    };
    for (const auto& item : cases) {
        for (const int sign : {-1, 1}) {
            MotorCharacterizationRecipe recipe;
            recipe.recipe_id = std::string("m1-sysid-") + item.condition +
                               (sign > 0 ? "-positive-v1" : "-negative-v1");
            recipe.motor_channel = 1;
            recipe.duty = sign * item.duty;
            recipe.duration_ms = item.duration_ms;
            recipe.maximum_duty = item.duty;
            recipe.maximum_duty_slew_per_s = 200.0 * item.duty;
            recipe.maximum_abs_arm_speed_rad_s = 12.0;
            recipe.minimum_battery_voltage_v = 6.5;
            recipe.maximum_battery_voltage_v = 8.5;
            recipe.terminal_bridge_mode = BridgeMode::standby;
            recipe.cooldown_ms = 5'000;
            assert(admits_attended_connected_recipe(recipe));

            recipe.duration_ms += 5;
            assert(!admits_attended_connected_recipe(recipe));
        }
    }
}

// The breakaway matrix uses longer low-duty pulses but a much tighter speed
// abort than the broad system-ID sweep. IDs cannot be reused with altered duty.
void test_breakaway_matrix_is_exactly_bounded()
{
    const double duties[] = {0.08, 0.09, 0.10, 0.11, 0.12, 0.13, 0.15};
    const char* conditions[] = {"d080-t400", "d090-t400", "d100-t400",
                                "d110-t400", "d120-t150", "d130-t125",
                                "d150-t100"};
    const int durations_ms[] = {400, 400, 400, 400, 150, 125, 100};
    for (int index = 0; index < 7; ++index) {
        for (const int sign : {-1, 1}) {
            MotorCharacterizationRecipe recipe;
            recipe.recipe_id = std::string("m1-sysid-") + conditions[index] +
                               (sign > 0 ? "-positive-v1" : "-negative-v1");
            recipe.motor_channel = 1;
            recipe.duty = sign * duties[index];
            recipe.duration_ms = durations_ms[index];
            recipe.maximum_duty = duties[index];
            recipe.maximum_duty_slew_per_s = 200.0 * duties[index];
            recipe.maximum_abs_arm_speed_rad_s = 4.0;
            recipe.minimum_battery_voltage_v = 6.5;
            recipe.maximum_battery_voltage_v = 8.5;
            recipe.terminal_bridge_mode = BridgeMode::standby;
            recipe.cooldown_ms = 5'000;
            assert(admits_attended_connected_recipe(recipe));

            recipe.maximum_abs_arm_speed_rad_s = 4.01;
            assert(!admits_attended_connected_recipe(recipe));
        }
    }
}

// Exercise the strict flat-YAML loader at the experiment's maximum duty. This
// complements the in-memory matrix test and guards parser ceilings separately.
void test_system_id_maximum_recipe_loads()
{
    const std::string path = "/tmp/pidpendulum-system-id-maximum.yaml";
    std::ofstream output(path);
    output << "schema_version: 1\n"
              "recipe_id: m1-sysid-d750-t050-positive-v1\n"
              "motor_channel: 1\n"
              "duty: 0.75\n"
              "duration_ms: 50\n"
              "maximum_duty: 0.75\n"
              "maximum_duty_slew_per_s: 150.0\n"
              "maximum_abs_arm_speed_rad_s: 12.0\n"
              "minimum_battery_voltage_v: 6.5\n"
              "maximum_battery_voltage_v: 8.5\n"
              "terminal_bridge_mode: standby\n"
              "cooldown_ms: 5000\n";
    output.close();
    MotorCharacterizationRecipe recipe;
    assert(load_motor_characterization_recipe(path, recipe));
    assert(admits_attended_connected_recipe(recipe));
    std::remove(path.c_str());
}

// A steady-decay recipe must preserve the exact five-second powered plateau,
// ten-second native terminal phase, bridge mode, and speed envelope. Changing
// any one field must revoke admission even when the identifier is unchanged.
void test_steady_decay_recipe_is_parsed_and_exactly_bounded()
{
    const std::string path = "/tmp/pidpendulum-steady-decay.yaml";
    std::ofstream output(path);
    output << "schema_version: 1\n"
              "recipe_id: m1-decay-d300-t5000-coast-positive-v1\n"
              "motor_channel: 1\n"
              "duty: 0.30\n"
              "duration_ms: 5000\n"
              "maximum_duty: 0.30\n"
              "maximum_duty_slew_per_s: 60.0\n"
              "maximum_abs_arm_speed_rad_s: 70.0\n"
              "minimum_battery_voltage_v: 6.5\n"
              "maximum_battery_voltage_v: 8.5\n"
              "terminal_bridge_mode: coast\n"
              "terminal_duration_ms: 10000\n"
              "cooldown_ms: 5000\n";
    output.close();
    MotorCharacterizationRecipe recipe;
    assert(load_motor_characterization_recipe(path, recipe));
    assert(recipe.terminal_bridge_mode == BridgeMode::coast);
    assert(recipe.terminal_duration_ms == 10'000U);
    assert(admits_attended_connected_recipe(recipe));

    recipe.terminal_duration_ms = 9995;
    assert(!admits_attended_connected_recipe(recipe));
    recipe.terminal_duration_ms = 10'000;
    recipe.terminal_bridge_mode = BridgeMode::brake;
    assert(!admits_attended_connected_recipe(recipe));
    std::remove(path.c_str());
}

/// Position-loop qualification authority is fixed by one exact named recipe.
void test_arm_position_qualification_is_exactly_bounded(const char* path)
{
    MotorCharacterizationRecipe recipe;
    assert(load_motor_characterization_recipe(path, recipe));
    assert(recipe.recipe_id ==
           "m1-arm-position-qualification-positive-v1");
    assert(recipe.maximum_duty == 0.125);
    assert(recipe.maximum_duty_slew_per_s == 0.25);
    assert(recipe.maximum_abs_arm_speed_rad_s == 1.0);
    assert(admits_attended_connected_recipe(recipe));
    recipe.maximum_duty = 0.126;
    assert(!admits_attended_connected_recipe(recipe));
}

/// The motion-triggered boost receives a new recipe identity and independently
/// fixed duty, slew, speed, and duration bounds before powered qualification.
void test_motion_boost_qualification_is_exactly_bounded(const char* path)
{
    MotorCharacterizationRecipe recipe;
    assert(load_motor_characterization_recipe(path, recipe));
    assert(recipe.recipe_id == "m1-arm-position-motion-boost-v1");
    assert(recipe.maximum_duty == 0.15);
    assert(recipe.maximum_duty_slew_per_s == 1.0);
    assert(recipe.maximum_abs_arm_speed_rad_s == 2.0);
    assert(admits_attended_connected_recipe(recipe));
    recipe.maximum_duty = 0.151;
    assert(!admits_attended_connected_recipe(recipe));
}

/// Long capture authority is a single exact 35-second identity; broadening the
/// shared parser ceiling does not admit arbitrary long motor recipes.
void test_attached_free_decay_capture_is_exactly_bounded(
    const char* path, const char* expected_id)
{
    MotorCharacterizationRecipe recipe;
    assert(load_motor_characterization_recipe(path, recipe));
    assert(recipe.recipe_id == expected_id);
    assert(recipe.duration_ms == 35'000);
    assert(recipe.maximum_duty == 0.15);
    assert(recipe.maximum_duty_slew_per_s == 1.0);
    assert(recipe.maximum_abs_arm_speed_rad_s == 2.0);
    assert(admits_attended_connected_recipe(recipe));
    recipe.duration_ms = 35'001;
    assert(!admits_attended_connected_recipe(recipe));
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
    assert(argc == 15);
    test_committed_recipe_loads(argv[1]);
    test_connected_candidate_requires_complete_verified_evidence(argv[2]);
    test_scope_recipe_is_denied_for_connected_operation(argv[1]);
    test_second_attended_pulse_is_exactly_bounded(argv[3]);
    test_motion_pulse_is_exactly_bounded(argv[4]);
    test_reverse_pulse_is_exactly_bounded(argv[5]);
    test_sweep_pulses_are_exactly_bounded(&argv[6]);
    test_system_id_matrix_is_exactly_bounded();
    test_breakaway_matrix_is_exactly_bounded();
    test_system_id_maximum_recipe_loads();
    test_steady_decay_recipe_is_parsed_and_exactly_bounded();
    test_arm_position_qualification_is_exactly_bounded(argv[10]);
    test_motion_boost_qualification_is_exactly_bounded(argv[11]);
    test_attached_free_decay_capture_is_exactly_bounded(
        argv[12], "m1-attached-free-decay-capture-v1");
    test_attached_free_decay_capture_is_exactly_bounded(
        argv[13], "m1-attached-free-decay-medium-v1");
    test_attached_free_decay_capture_is_exactly_bounded(
        argv[14], "m1-manual-free-decay-10deg-v1");
    test_duplicate_field_is_rejected(argv[1]);
    return 0;
}
