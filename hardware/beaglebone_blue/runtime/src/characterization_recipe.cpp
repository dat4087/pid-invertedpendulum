#include <pidpendulum/characterization_recipe.hpp>

#include <charconv>
#include <cmath>
#include <fstream>
#include <limits>
#include <string>

namespace pidpendulum {
namespace {

/// Restrict identities to an unquoted JSON-safe, path-independent alphabet.
bool valid_identifier(const std::string& value) noexcept
{
    if (value.empty() || value.size() > 64U) {
        return false;
    }
    for (const char character : value) {
        const bool accepted =
            (character >= 'a' && character <= 'z') ||
            (character >= 'A' && character <= 'Z') ||
            (character >= '0' && character <= '9') || character == '-' ||
            character == '_' || character == '.';
        if (!accepted) {
            return false;
        }
    }
    return true;
}

/// Strip surrounding ASCII whitespace without accepting YAML transformations.
std::string trim(const std::string& value)
{
    const auto first = value.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) {
        return {};
    }
    const auto last = value.find_last_not_of(" \t\r\n");
    return value.substr(first, last - first + 1U);
}

/// Parse a complete base-10 integer token without suffixes or coercion.
template <typename Integer>
bool parse_integer(const std::string& text, Integer& value) noexcept
{
    const char* begin = text.data();
    const char* end = begin + text.size();
    const auto result = std::from_chars(begin, end, value, 10);
    return !text.empty() && result.ec == std::errc {} && result.ptr == end;
}

/// Parse one complete finite decimal; startup inherits the process C locale.
bool parse_double(const std::string& text, double& value) noexcept
{
    try {
        std::size_t used = 0;
        value = std::stod(text, &used);
        return used == text.size() && std::isfinite(value);
    } catch (...) {
        return false;
    }
}

} // namespace

bool load_motor_characterization_recipe(
    const std::string& path, MotorCharacterizationRecipe& recipe) noexcept
{
    try {
        std::ifstream stream(path);
        if (!stream) {
            return false;
        }
        MotorCharacterizationRecipe parsed {};
        std::uint32_t fields = 0;
        constexpr std::uint32_t required_fields = (1U << 12U) - 1U;
        std::string line;
        while (std::getline(stream, line)) {
            const std::string content = trim(line);
            if (content.empty() || content.front() == '#') {
                continue;
            }
            const auto separator = content.find(':');
            if (separator == std::string::npos ||
                content.find(':', separator + 1U) != std::string::npos) {
                return false;
            }
            const std::string key = trim(content.substr(0, separator));
            const std::string value = trim(content.substr(separator + 1U));
            std::uint32_t bit = 0;
            int integer = 0;
            if (key == "schema_version" && parse_integer(value, integer) &&
                integer == 1) {
                parsed.schema_version = 1;
                bit = 1U << 0U;
            } else if (key == "recipe_id" && !value.empty()) {
                parsed.recipe_id = value;
                bit = 1U << 1U;
            } else if (key == "motor_channel" && parse_integer(value, integer)) {
                parsed.motor_channel = integer;
                bit = 1U << 2U;
            } else if (key == "duty" && parse_double(value, parsed.duty)) {
                bit = 1U << 3U;
            } else if (key == "duration_ms" && parse_integer(value, parsed.duration_ms)) {
                bit = 1U << 4U;
            } else if (key == "maximum_duty" &&
                       parse_double(value, parsed.maximum_duty)) {
                bit = 1U << 5U;
            } else if (key == "maximum_duty_slew_per_s" &&
                       parse_double(value, parsed.maximum_duty_slew_per_s)) {
                bit = 1U << 6U;
            } else if (key == "maximum_abs_arm_speed_rad_s" &&
                       parse_double(value, parsed.maximum_abs_arm_speed_rad_s)) {
                bit = 1U << 7U;
            } else if (key == "minimum_battery_voltage_v" &&
                       parse_double(value, parsed.minimum_battery_voltage_v)) {
                bit = 1U << 8U;
            } else if (key == "maximum_battery_voltage_v" &&
                       parse_double(value, parsed.maximum_battery_voltage_v)) {
                bit = 1U << 9U;
            } else if (key == "terminal_bridge_mode" &&
                       (value == "standby" || value == "coast" ||
                        value == "brake")) {
                parsed.terminal_bridge_mode =
                    value == "coast"   ? BridgeMode::coast
                    : value == "brake" ? BridgeMode::brake
                                         : BridgeMode::standby;
                bit = 1U << 10U;
            } else if (key == "cooldown_ms" &&
                       parse_integer(value, parsed.cooldown_ms)) {
                bit = 1U << 11U;
            } else if (key == "terminal_duration_ms" &&
                       parse_integer(value, parsed.terminal_duration_ms)) {
                bit = 1U << 12U;
            } else {
                return false;
            }
            if ((fields & bit) != 0U) {
                return false;
            }
            fields |= bit;
        }
        const bool terminal_phase_valid =
            (parsed.terminal_duration_ms == 0U &&
             parsed.terminal_bridge_mode == BridgeMode::standby) ||
            (parsed.terminal_duration_ms >= 1000U &&
             parsed.terminal_duration_ms <= 20'000U &&
             (parsed.terminal_bridge_mode == BridgeMode::coast ||
              parsed.terminal_bridge_mode == BridgeMode::brake));
        const bool valid = (fields & required_fields) == required_fields &&
                           valid_identifier(parsed.recipe_id) &&
                           parsed.motor_channel == 1 &&
                           parsed.duty != 0.0 &&
                           std::abs(parsed.duty) <= 0.75 &&
                           parsed.duration_ms > 0 && parsed.duration_ms <= 60'000 &&
                           parsed.maximum_duty > 0.0 &&
                           parsed.maximum_duty <= 0.75 &&
                           std::abs(parsed.duty) <= parsed.maximum_duty &&
                           parsed.maximum_duty_slew_per_s > 0.0 &&
                           parsed.maximum_duty_slew_per_s <= 150.0 &&
                           parsed.maximum_abs_arm_speed_rad_s > 0.0 &&
                           parsed.minimum_battery_voltage_v >= 6.5 &&
                           parsed.maximum_battery_voltage_v <= 8.5 &&
                           parsed.maximum_battery_voltage_v >
                               parsed.minimum_battery_voltage_v &&
                           parsed.cooldown_ms >= 1000 &&
                           parsed.cooldown_ms <= 60'000 && terminal_phase_valid;
        if (!valid) {
            return false;
        }
        recipe = parsed;
        return true;
    } catch (...) {
        return false;
    }
}

ConnectedTestDenial evaluate_connected_test_admission(
    const MotorCharacterizationRecipe& recipe,
    const ConnectedTestSafetyEvidence& evidence) noexcept
{
    ConnectedTestDenial denial = ConnectedTestDenial::none;
    const bool recipe_bounded =
        std::isfinite(recipe.duty) && recipe.duty != 0.0 &&
        std::abs(recipe.duty) <= 0.02 && recipe.duration_ms > 0 &&
        recipe.duration_ms <= 50 && std::isfinite(recipe.maximum_duty) &&
        recipe.maximum_duty > 0.0 && recipe.maximum_duty <= 0.02 &&
        std::abs(recipe.duty) <= recipe.maximum_duty &&
        std::isfinite(recipe.maximum_duty_slew_per_s) &&
        recipe.maximum_duty_slew_per_s > 0.0 &&
        recipe.maximum_duty_slew_per_s <= 4.0 &&
        std::isfinite(recipe.maximum_abs_arm_speed_rad_s) &&
        recipe.maximum_abs_arm_speed_rad_s > 0.0 &&
        recipe.maximum_abs_arm_speed_rad_s <= 1.0 &&
        recipe.terminal_bridge_mode == BridgeMode::standby &&
        recipe.cooldown_ms >= 10'000;
    if (!recipe_bounded) {
        denial = denial | ConnectedTestDenial::recipe_authority;
    }
    if (!evidence.mechanism_restrained) {
        denial = denial | ConnectedTestDenial::mechanism;
    }
    if (!evidence.estop_accessible) {
        denial = denial | ConnectedTestDenial::estop;
    }
    if (!std::isfinite(evidence.fuse_rating_a) ||
        evidence.fuse_rating_a <= 0.0 || evidence.fuse_rating_a > 1.0) {
        denial = denial | ConnectedTestDenial::fuse;
    }
    if (!evidence.current_measurement_installed ||
        !std::isfinite(evidence.current_measurement_range_a) ||
        evidence.current_measurement_range_a < 1.0) {
        denial = denial | ConnectedTestDenial::current_measurement;
    }
    const bool watchdog_valid =
        evidence.watchdog_disconnect_tested &&
        evidence.watchdog_timeout_ms > 0 &&
        evidence.watchdog_timeout_ms <= 250 &&
        (evidence.watchdog_target ==
             IndependentDisconnectTarget::motor_power ||
         evidence.watchdog_target ==
             IndependentDisconnectTarget::driver_standby);
    if (!watchdog_valid) {
        denial = denial | ConnectedTestDenial::independent_watchdog;
    }
    return denial;
}

bool admits_attended_connected_recipe(
    const MotorCharacterizationRecipe& recipe) noexcept
{
    struct AllowedSystemIdRecipe {
        const char* id;
        double duty;
        int duration_ms;
        double maximum_speed_rad_s = 12.0;
    };
    // This table is the native authority for generated contiguous-run recipes.
    // Every sign/duty/duration combination is explicit; configuration cannot
    // expand the experiment beyond these reviewed pulse energies.
    static constexpr AllowedSystemIdRecipe system_id_recipes[] = {
        {"m1-sysid-d080-t400-positive-v1", 0.08, 400, 4.0},
        {"m1-sysid-d080-t400-negative-v1", -0.08, 400, 4.0},
        {"m1-sysid-d090-t400-positive-v1", 0.09, 400, 4.0},
        {"m1-sysid-d090-t400-negative-v1", -0.09, 400, 4.0},
        {"m1-sysid-d100-t400-positive-v1", 0.10, 400, 4.0},
        {"m1-sysid-d100-t400-negative-v1", -0.10, 400, 4.0},
        {"m1-sysid-d110-t400-positive-v1", 0.11, 400, 4.0},
        {"m1-sysid-d110-t400-negative-v1", -0.11, 400, 4.0},
        {"m1-sysid-d120-t150-positive-v1", 0.12, 150, 4.0},
        {"m1-sysid-d120-t150-negative-v1", -0.12, 150, 4.0},
        {"m1-sysid-d130-t125-positive-v1", 0.13, 125, 4.0},
        {"m1-sysid-d130-t125-negative-v1", -0.13, 125, 4.0},
        {"m1-sysid-d150-t100-positive-v1", 0.15, 100, 4.0},
        {"m1-sysid-d150-t100-negative-v1", -0.15, 100, 4.0},
        {"m1-sysid-d125-t250-positive-v1", 0.125, 250, 12.0},
        {"m1-sysid-d125-t250-negative-v1", -0.125, 250, 12.0},
        {"m1-sysid-d150-t250-positive-v1", 0.15, 250, 12.0},
        {"m1-sysid-d150-t250-negative-v1", -0.15, 250, 12.0},
        {"m1-sysid-d200-t100-positive-v1", 0.20, 100},
        {"m1-sysid-d200-t100-negative-v1", -0.20, 100},
        {"m1-sysid-d200-t250-positive-v1", 0.20, 250},
        {"m1-sysid-d200-t250-negative-v1", -0.20, 250},
        {"m1-sysid-d200-t500-positive-v1", 0.20, 500},
        {"m1-sysid-d200-t500-negative-v1", -0.20, 500},
        {"m1-sysid-d250-t250-positive-v1", 0.25, 250},
        {"m1-sysid-d250-t250-negative-v1", -0.25, 250},
        {"m1-sysid-d250-t500-positive-v1", 0.25, 500},
        {"m1-sysid-d250-t500-negative-v1", -0.25, 500},
        {"m1-sysid-d350-t100-positive-v1", 0.35, 100},
        {"m1-sysid-d350-t100-negative-v1", -0.35, 100},
        {"m1-sysid-d350-t250-positive-v1", 0.35, 250},
        {"m1-sysid-d350-t250-negative-v1", -0.35, 250},
        {"m1-sysid-d500-t050-positive-v1", 0.50, 50},
        {"m1-sysid-d500-t050-negative-v1", -0.50, 50},
        {"m1-sysid-d500-t100-positive-v1", 0.50, 100},
        {"m1-sysid-d500-t100-negative-v1", -0.50, 100},
        {"m1-sysid-d750-t025-positive-v1", 0.75, 25},
        {"m1-sysid-d750-t025-negative-v1", -0.75, 25},
        {"m1-sysid-d750-t050-positive-v1", 0.75, 50},
        {"m1-sysid-d750-t050-negative-v1", -0.75, 50},
    };
    bool system_id_pulse = false;
    double system_id_maximum_speed_rad_s = 0.0;
    for (const auto& allowed : system_id_recipes) {
        if (recipe.recipe_id == allowed.id && recipe.duty == allowed.duty &&
            recipe.duration_ms == allowed.duration_ms) {
            system_id_pulse = true;
            system_id_maximum_speed_rad_s = allowed.maximum_speed_rad_s;
            break;
        }
    }
    struct AllowedDecayRecipe {
        const char* id;
        double duty;
        BridgeMode mode;
    };
    // Exact identities bind every five-second plateau to one ten-second
    // terminal mode. A similarly named file cannot select a new magnitude,
    // sign, duration, bridge state, or speed envelope.
    static constexpr AllowedDecayRecipe decay_recipes[] = {
        {"m1-decay-d150-t5000-coast-positive-v1", 0.15, BridgeMode::coast},
        {"m1-decay-d150-t5000-coast-negative-v1", -0.15, BridgeMode::coast},
        {"m1-decay-d150-t5000-brake-positive-v1", 0.15, BridgeMode::brake},
        {"m1-decay-d150-t5000-brake-negative-v1", -0.15, BridgeMode::brake},
        {"m1-decay-d200-t5000-coast-positive-v1", 0.20, BridgeMode::coast},
        {"m1-decay-d200-t5000-coast-negative-v1", -0.20, BridgeMode::coast},
        {"m1-decay-d200-t5000-brake-positive-v1", 0.20, BridgeMode::brake},
        {"m1-decay-d200-t5000-brake-negative-v1", -0.20, BridgeMode::brake},
        {"m1-decay-d300-t5000-coast-positive-v1", 0.30, BridgeMode::coast},
        {"m1-decay-d300-t5000-coast-negative-v1", -0.30, BridgeMode::coast},
        {"m1-decay-d300-t5000-brake-positive-v1", 0.30, BridgeMode::brake},
        {"m1-decay-d300-t5000-brake-negative-v1", -0.30, BridgeMode::brake},
        {"m1-decay-d400-t5000-coast-positive-v1", 0.40, BridgeMode::coast},
        {"m1-decay-d400-t5000-coast-negative-v1", -0.40, BridgeMode::coast},
        {"m1-decay-d400-t5000-brake-positive-v1", 0.40, BridgeMode::brake},
        {"m1-decay-d400-t5000-brake-negative-v1", -0.40, BridgeMode::brake},
        {"m1-decay-d500-t5000-coast-positive-v1", 0.50, BridgeMode::coast},
        {"m1-decay-d500-t5000-coast-negative-v1", -0.50, BridgeMode::coast},
        {"m1-decay-d500-t5000-brake-positive-v1", 0.50, BridgeMode::brake},
        {"m1-decay-d500-t5000-brake-negative-v1", -0.50, BridgeMode::brake},
        {"m1-decay-d650-t5000-coast-positive-v1", 0.65, BridgeMode::coast},
        {"m1-decay-d650-t5000-coast-negative-v1", -0.65, BridgeMode::coast},
        {"m1-decay-d650-t5000-brake-positive-v1", 0.65, BridgeMode::brake},
        {"m1-decay-d650-t5000-brake-negative-v1", -0.65, BridgeMode::brake},
    };
    bool decay_run = false;
    for (const auto& allowed : decay_recipes) {
        if (recipe.recipe_id == allowed.id && recipe.duty == allowed.duty &&
            recipe.terminal_bridge_mode == allowed.mode) {
            decay_run = true;
            break;
        }
    }
    const bool first_pulse =
        recipe.recipe_id == "m1-first-connected-candidate-v1" &&
        std::abs(recipe.duty) == 0.02 && recipe.duration_ms == 50 &&
        recipe.maximum_duty == 0.02 &&
        recipe.maximum_duty_slew_per_s == 4.0;
    const bool second_pulse =
        recipe.recipe_id == "m1-connected-step2-v1" &&
        std::abs(recipe.duty) == 0.05 && recipe.duration_ms == 100 &&
        recipe.maximum_duty == 0.05 &&
        recipe.maximum_duty_slew_per_s == 10.0;
    const bool motion_pulse =
        recipe.recipe_id == "m1-connected-step3-v1" &&
        std::abs(recipe.duty) == 0.15 && recipe.duration_ms == 250 &&
        recipe.maximum_duty == 0.15 &&
        recipe.maximum_duty_slew_per_s == 30.0 &&
        recipe.maximum_abs_arm_speed_rad_s == 2.0;
    const bool reverse_pulse =
        recipe.recipe_id == "m1-connected-reverse-v1" &&
        recipe.duty == -0.15 && recipe.duration_ms == 250 &&
        recipe.maximum_duty == 0.15 &&
        recipe.maximum_duty_slew_per_s == 30.0 &&
        recipe.maximum_abs_arm_speed_rad_s == 2.0;
    const bool sweep_pulse =
        ((recipe.recipe_id == "m1-sweep-positive20-v1" &&
          recipe.duty == 0.20) ||
         (recipe.recipe_id == "m1-sweep-negative20-v1" &&
          recipe.duty == -0.20) ||
         (recipe.recipe_id == "m1-sweep-positive25-v1" &&
          recipe.duty == 0.25) ||
         (recipe.recipe_id == "m1-sweep-negative25-v1" &&
          recipe.duty == -0.25)) &&
        recipe.duration_ms == 250 &&
        recipe.maximum_duty == std::abs(recipe.duty) &&
        recipe.maximum_duty_slew_per_s == 200.0 * std::abs(recipe.duty) &&
        recipe.maximum_abs_arm_speed_rad_s == 5.0;
    const bool system_id_bounds =
        system_id_pulse && recipe.maximum_duty == std::abs(recipe.duty) &&
        recipe.maximum_duty_slew_per_s == 200.0 * std::abs(recipe.duty) &&
        recipe.maximum_abs_arm_speed_rad_s == system_id_maximum_speed_rad_s &&
        recipe.cooldown_ms >= 5'000;
    const bool decay_bounds =
        decay_run && recipe.duration_ms == 5'000 &&
        recipe.terminal_duration_ms == 10'000 &&
        recipe.maximum_duty == std::abs(recipe.duty) &&
        recipe.maximum_duty_slew_per_s == 200.0 * std::abs(recipe.duty) &&
        recipe.maximum_abs_arm_speed_rad_s == 70.0 &&
        recipe.cooldown_ms >= 5'000;
    const bool arm_position_qualification =
        recipe.recipe_id == "m1-arm-position-qualification-positive-v1" &&
        recipe.duty == 0.001 && recipe.duration_ms == 4'000 &&
        recipe.maximum_duty == 0.125 &&
        recipe.maximum_duty_slew_per_s == 0.25 &&
        recipe.maximum_abs_arm_speed_rad_s == 1.0 &&
        recipe.cooldown_ms >= 10'000;
    const bool motion_boost_qualification =
        recipe.recipe_id == "m1-arm-position-motion-boost-v1" &&
        recipe.duty == 0.001 && recipe.duration_ms == 4'000 &&
        recipe.maximum_duty == 0.15 &&
        recipe.maximum_duty_slew_per_s == 1.0 &&
        recipe.maximum_abs_arm_speed_rad_s == 2.0 &&
        recipe.cooldown_ms >= 10'000;
    const bool attached_free_decay_capture =
        (recipe.recipe_id == "m1-attached-free-decay-capture-v1" ||
         recipe.recipe_id == "m1-attached-free-decay-medium-v1") &&
        recipe.duty == 0.001 && recipe.duration_ms == 35'000 &&
        recipe.maximum_duty == 0.15 &&
        recipe.maximum_duty_slew_per_s == 1.0 &&
        recipe.maximum_abs_arm_speed_rad_s == 2.0 &&
        recipe.cooldown_ms >= 10'000;
    const bool manual_free_decay_capture =
        recipe.recipe_id == "m1-manual-free-decay-10deg-v1" &&
        recipe.duty == 0.001 && recipe.duration_ms == 35'000 &&
        recipe.maximum_duty == 0.15 &&
        recipe.maximum_duty_slew_per_s == 1.0 &&
        recipe.maximum_abs_arm_speed_rad_s == 2.0 &&
        recipe.cooldown_ms >= 10'000;
    return (first_pulse || second_pulse || motion_pulse || reverse_pulse ||
            sweep_pulse || system_id_bounds || decay_bounds || arm_position_qualification ||
            motion_boost_qualification || attached_free_decay_capture ||
            manual_free_decay_capture) &&
           recipe.motor_channel == 1 &&
           std::isfinite(recipe.duty) &&
           ((system_id_pulse && recipe.maximum_abs_arm_speed_rad_s ==
                                    system_id_maximum_speed_rad_s) ||
            (decay_run && recipe.maximum_abs_arm_speed_rad_s == 70.0) ||
            (sweep_pulse && recipe.maximum_abs_arm_speed_rad_s == 5.0) ||
            arm_position_qualification ||
            motion_boost_qualification ||
            attached_free_decay_capture ||
            manual_free_decay_capture ||
            ((motion_pulse || reverse_pulse) &&
             recipe.maximum_abs_arm_speed_rad_s == 2.0) ||
            (!(motion_pulse || reverse_pulse || sweep_pulse || system_id_pulse ||
               decay_run ||
               motion_boost_qualification) &&
             recipe.maximum_abs_arm_speed_rad_s == 1.0)) &&
           recipe.minimum_battery_voltage_v == 6.5 &&
           recipe.maximum_battery_voltage_v == 8.5 &&
           ((decay_run && (recipe.terminal_bridge_mode == BridgeMode::coast ||
                           recipe.terminal_bridge_mode == BridgeMode::brake)) ||
            (!decay_run &&
             recipe.terminal_bridge_mode == BridgeMode::standby)) &&
           (system_id_pulse || decay_run || recipe.cooldown_ms >= 10'000);
}

} // namespace pidpendulum
