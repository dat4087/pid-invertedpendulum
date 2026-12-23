#include <pidpendulum/characterization_backend.hpp>

#include <time.h>

#include <cerrno>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>

// Read-only 200 Hz pendulum ADC gap capture. This executable deliberately never
// constructs a motor backend or accepts a motor command. Samples are buffered
// in memory and serialized only after acquisition so filesystem or terminal I/O
// cannot introduce timing gaps into the measurement loop.

namespace {

constexpr const char* e1_position_path =
    "/sys/devices/platform/ocp/48300000.epwmss/48300180.eqep/position";
constexpr std::int64_t period_ns = 5'000'000;
constexpr int default_duration_s = 30;
constexpr int maximum_duration_s = 120;

struct GapSample {
    std::uint32_t sequence = 0;
    std::int64_t scheduled_ns = 0;
    std::int64_t acquired_ns = 0;
    std::int64_t arm_count = 0;
    std::uint16_t pendulum_adc = 0;
    double battery_v = 0.0;
};

/// Add nanoseconds to an absolute CLOCK_MONOTONIC deadline.
timespec add_ns(timespec value, const std::int64_t increment_ns)
{
    value.tv_sec += increment_ns / 1'000'000'000;
    value.tv_nsec += increment_ns % 1'000'000'000;
    if (value.tv_nsec >= 1'000'000'000) {
        ++value.tv_sec;
        value.tv_nsec -= 1'000'000'000;
    }
    return value;
}

/// Convert a timespec to the signed nanosecond representation used in logs.
std::int64_t to_ns(const timespec& value)
{
    return static_cast<std::int64_t>(value.tv_sec) * 1'000'000'000 +
           value.tv_nsec;
}

/// Sleep to an absolute release and retry only an interrupted system call.
bool sleep_until(const timespec& release)
{
    int result = 0;
    do {
        result = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &release,
                                 nullptr);
    } while (result == EINTR);
    return result == 0;
}

/// Parse a bounded whole-second duration without accepting ambiguous options.
bool parse_duration(const int argc, char** argv, int& duration_s)
{
    duration_s = default_duration_s;
    if (argc == 1) {
        return true;
    }
    if (argc != 3 || std::string(argv[1]) != "--seconds") {
        return false;
    }
    try {
        std::size_t consumed = 0;
        const int parsed = std::stoi(argv[2], &consumed);
        if (consumed != std::string(argv[2]).size() || parsed < 1 ||
            parsed > maximum_duration_s) {
            return false;
        }
        duration_s = parsed;
        return true;
    } catch (...) {
        return false;
    }
}

/// Acquire a fixed record count from the same read-only API used elsewhere.
int run(const int duration_s)
{
    pidpendulum::BlueCharacterizationSensorApi sensors(e1_position_path);
    if (!sensors.initialize()) {
        std::cerr << "pendulum gap sensor initialization failed\n";
        return EXIT_FAILURE;
    }
    const std::size_t record_count = static_cast<std::size_t>(duration_s) * 200;
    std::vector<GapSample> records;
    records.reserve(record_count);

    timespec release {};
    if (clock_gettime(CLOCK_MONOTONIC, &release) != 0) {
        sensors.cleanup();
        std::cerr << "CLOCK_MONOTONIC acquisition failed\n";
        return EXIT_FAILURE;
    }
    release = add_ns(release, 1'000'000'000);
    std::cerr << '\a' << "PEN009_CAPTURE_START seconds=" << duration_s
              << " rate_hz=200 motor_api=absent\n";

    bool success = true;
    for (std::size_t index = 0; index < record_count; ++index) {
        if (!sleep_until(release)) {
            success = false;
            break;
        }
        GapSample sample;
        sample.sequence = static_cast<std::uint32_t>(index + 1);
        sample.scheduled_ns = to_ns(release);
        if (!sensors.read_arm_count(sample.arm_count) ||
            !sensors.read_pendulum_adc(sample.pendulum_adc) ||
            !sensors.read_battery_voltage(sample.battery_v)) {
            success = false;
            break;
        }
        sample.acquired_ns = sensors.monotonic_time_ns();
        if (sample.acquired_ns < 0) {
            success = false;
            break;
        }
        records.push_back(sample);
        release = add_ns(release, period_ns);
    }
    success = sensors.cleanup() && success;
    if (!success || records.size() != record_count) {
        std::cerr << "pendulum gap acquisition failed records=" << records.size()
                  << " expected=" << record_count << '\n';
        return EXIT_FAILURE;
    }

    // JSON Lines keeps the trace streamable and directly compatible with the
    // repository's Python analysis conventions. Serialization occurs only
    // after all timing-sensitive sampling has completed.
    for (const auto& sample : records) {
        std::cout << "{\"type\":\"pen009_sample\",\"sequence\":"
                  << sample.sequence << ",\"scheduled_ns\":"
                  << sample.scheduled_ns << ",\"acquired_ns\":"
                  << sample.acquired_ns << ",\"arm_count\":"
                  << sample.arm_count << ",\"pendulum_adc\":"
                  << sample.pendulum_adc << ",\"battery_v\":"
                  << sample.battery_v << "}\n";
    }
    std::cerr << '\a' << "PEN009_CAPTURE_COMPLETE records=" << records.size()
              << '\n';
    return EXIT_SUCCESS;
}

} // namespace

/// Run a bounded sensor-only capture; usage errors cannot enable motor output.
int main(const int argc, char** argv)
{
    int duration_s = 0;
    if (!parse_duration(argc, argv, duration_s)) {
        std::cerr << "usage: " << argv[0]
                  << " [--seconds 1..120]\n";
        return EXIT_FAILURE;
    }
    return run(duration_s);
}
