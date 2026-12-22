#include <pidpendulum/characterization_backend.hpp>

#include <unistd.h>

#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <limits>

// Read-only target diagnostic for the exact acquisition path used before M1.
// It never constructs or initializes a motor API/backend.

namespace {

constexpr const char* e1_position_path =
    "/sys/devices/platform/ocp/48300000.epwmss/48300180.eqep/position";

/// Acquire a short bounded sample window and report observed channel ranges.
int run()
{
    pidpendulum::BlueCharacterizationSensorApi sensors(e1_position_path);
    if (!sensors.initialize()) {
        std::cerr << "characterization sensor initialization failed\n";
        return EXIT_FAILURE;
    }
    std::int64_t arm_min = std::numeric_limits<std::int64_t>::max();
    std::int64_t arm_max = std::numeric_limits<std::int64_t>::min();
    std::uint16_t adc_min = std::numeric_limits<std::uint16_t>::max();
    std::uint16_t adc_max = 0;
    double battery_min = std::numeric_limits<double>::infinity();
    double battery_max = 0.0;
    bool success = true;
    for (int sample = 0; sample < 20; ++sample) {
        std::int64_t arm = 0;
        std::uint16_t adc = 0;
        double battery = 0.0;
        if (!sensors.read_arm_count(arm) ||
            !sensors.read_pendulum_adc(adc) ||
            !sensors.read_battery_voltage(battery) ||
            sensors.monotonic_time_ns() < 0) {
            success = false;
            break;
        }
        arm_min = std::min(arm_min, arm);
        arm_max = std::max(arm_max, arm);
        adc_min = std::min(adc_min, adc);
        adc_max = std::max(adc_max, adc);
        battery_min = std::min(battery_min, battery);
        battery_max = std::max(battery_max, battery);
        usleep(5'000);
    }
    success = sensors.cleanup() && success;
    if (!success) {
        std::cerr << "characterization sensor acquisition failed\n";
        return EXIT_FAILURE;
    }
    std::cout << "SENSOR_TEST_OK samples=20 arm_min=" << arm_min
              << " arm_max=" << arm_max << " adc_min=" << adc_min
              << " adc_max=" << adc_max << " battery_min_v=" << battery_min
              << " battery_max_v=" << battery_max << '\n';
    return EXIT_SUCCESS;
}

} // namespace

/// Run the fixed read-only diagnostic without accepting motor-related options.
int main() { return run(); }
