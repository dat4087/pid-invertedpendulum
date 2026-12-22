#include <pidpendulum/characterization_recipe.hpp>

#include <cassert>
#include <cmath>
#include <fstream>
#include <string>

namespace {

using namespace pidpendulum;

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
    assert(argc == 2);
    test_committed_recipe_loads(argv[1]);
    test_duplicate_field_is_rejected(argv[1]);
    return 0;
}
