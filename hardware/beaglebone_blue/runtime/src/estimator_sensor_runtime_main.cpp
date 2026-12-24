#include <pidpendulum/characterization_backend.hpp>
#include <pidpendulum/nonlinear_state_estimator.hpp>

#include <time.h>

#include <cerrno>
#include <cstdint>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

// Read-only native-estimator qualification at 200 Hz. This executable links
// the encoder/ADC sensor API but deliberately does not construct, initialize,
// or link a motor backend. Records are preallocated and written only after the
// bounded acquisition so terminal and filesystem latency cannot perturb it.

namespace {

constexpr const char* e1_position_path =
    "/sys/devices/platform/ocp/48300000.epwmss/48300180.eqep/position";
constexpr std::int64_t period_ns = 5'000'000;
constexpr int default_duration_s = 30;
constexpr int maximum_duration_s = 120;

/// One complete raw/native-estimator record retained outside the output path.
struct EstimatorRecord {
    std::int64_t scheduled_ns = 0;
    pidpendulum::RawSample raw {};
    pidpendulum::EstimatedState estimate {};
    std::array<double, 16> covariance {};
    bool pendulum_measurement_accepted = false;
    std::uint64_t rejected_pendulum_measurement_count = 0;
    double pendulum_innovation_rad = 0.0;
    double pendulum_innovation_gate_rad = 0.0;
    std::uint64_t consecutive_pendulum_rejections = 0;
    bool pendulum_prediction_valid = false;
    std::uint64_t pendulum_reacquisition_progress = 0;
    std::uint64_t completed_pendulum_reacquisitions = 0;
};

/// Add nanoseconds to a normalized absolute CLOCK_MONOTONIC release.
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

/// Convert a POSIX timespec to the contract's monotonic nanoseconds.
std::int64_t to_ns(const timespec& value)
{
    return static_cast<std::int64_t>(value.tv_sec) * 1'000'000'000 +
           value.tv_nsec;
}

/// Wait for one absolute release, retrying only interruptible system calls.
bool sleep_until(const timespec& release)
{
    int result = 0;
    do {
        result = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &release,
                                 nullptr);
    } while (result == EINTR);
    return result == 0;
}

/// Accept only a bounded whole-second run duration.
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

/// Acquire one raw sample without manufacturing validity on failed channels.
pidpendulum::RawSample acquire(
    pidpendulum::CharacterizationSensorApi& sensors,
    const std::uint64_t sequence) noexcept
{
    using namespace pidpendulum;
    RawSample sample {};
    sample.sequence = sequence;
    sample.timestamp_ns = sensors.monotonic_time_ns();
    if (sample.timestamp_ns < 0) {
        sample.faults = Fault::backend_error;
        return sample;
    }
    if (sensors.read_arm_count(sample.arm_encoder_count)) {
        sample.validity = sample.validity | Validity::arm_encoder;
    }
    if (sensors.read_pendulum_adc(sample.pendulum_adc_count)) {
        sample.validity = sample.validity | Validity::pendulum_adc;
    }
    if (sensors.read_battery_voltage(sample.battery_voltage_v)) {
        sample.validity = sample.validity | Validity::battery_voltage;
    }
    const Validity required = Validity::arm_encoder | Validity::pendulum_adc;
    if ((static_cast<std::uint32_t>(sample.validity) &
         static_cast<std::uint32_t>(required)) !=
        static_cast<std::uint32_t>(required)) {
        sample.faults = sample.faults | Fault::sensor_invalid;
    }
    return sample;
}

/// Write one exact JSON-lines record for deterministic host replay.
void write_record(const EstimatorRecord& record)
{
    const auto& raw = record.raw;
    const auto& state = record.estimate;
    std::cout << "{\"type\":\"estimator_sensor_sample\",\"scheduled_ns\":"
              << record.scheduled_ns << ",\"raw\":{\"schema_version\":"
              << raw.schema_version << ",\"validity\":"
              << static_cast<std::uint32_t>(raw.validity) << ",\"faults\":"
              << static_cast<std::uint32_t>(raw.faults) << ",\"sequence\":"
              << raw.sequence << ",\"timestamp_ns\":" << raw.timestamp_ns
              << ",\"arm_encoder_count\":" << raw.arm_encoder_count
              << ",\"pendulum_adc_count\":" << raw.pendulum_adc_count
              << ",\"battery_voltage_v\":" << raw.battery_voltage_v
              << "},\"estimate\":{\"schema_version\":"
              << state.schema_version << ",\"validity\":"
              << static_cast<std::uint32_t>(state.validity) << ",\"faults\":"
              << static_cast<std::uint32_t>(state.faults) << ",\"sequence\":"
              << state.sequence << ",\"timestamp_ns\":" << state.timestamp_ns
              << ",\"arm_position_rad\":" << state.arm_position_rad
              << ",\"pendulum_position_rad\":"
              << state.pendulum_position_rad << ",\"arm_velocity_rad_s\":"
              << state.arm_velocity_rad_s
              << ",\"pendulum_velocity_rad_s\":"
              << state.pendulum_velocity_rad_s << "},\"covariance\":[";
    for (std::size_t index = 0; index < record.covariance.size(); ++index) {
        if (index != 0) {
            std::cout << ',';
        }
        std::cout << record.covariance[index];
    }
    std::cout << "],\"pendulum_measurement_accepted\":"
              << (record.pendulum_measurement_accepted ? "true" : "false")
              << ",\"rejected_pendulum_measurement_count\":"
              << record.rejected_pendulum_measurement_count
              << ",\"pendulum_innovation_rad\":"
              << record.pendulum_innovation_rad
              << ",\"pendulum_innovation_gate_rad\":"
              << record.pendulum_innovation_gate_rad
              << ",\"consecutive_pendulum_rejections\":"
              << record.consecutive_pendulum_rejections
              << ",\"pendulum_prediction_valid\":"
              << (record.pendulum_prediction_valid ? "true" : "false")
              << ",\"pendulum_reacquisition_progress\":"
              << record.pendulum_reacquisition_progress
              << ",\"completed_pendulum_reacquisitions\":"
              << record.completed_pendulum_reacquisitions << "}\n";
}

/// Run the bounded sensor-only acquisition and estimator evaluation.
int run(const int duration_s)
{
    pidpendulum::BlueCharacterizationSensorApi sensors(e1_position_path);
    if (!sensors.initialize()) {
        std::cerr << "estimator sensor initialization failed\n";
        return EXIT_FAILURE;
    }
    pidpendulum::NonlinearStateEstimator estimator;
    const std::size_t record_count = static_cast<std::size_t>(duration_s) * 200U;
    std::vector<EstimatorRecord> records;
    records.reserve(record_count);

    timespec release {};
    if (clock_gettime(CLOCK_MONOTONIC, &release) != 0) {
        sensors.cleanup();
        std::cerr << "CLOCK_MONOTONIC acquisition failed\n";
        return EXIT_FAILURE;
    }
    release = add_ns(release, 1'000'000'000);
    std::cerr << '\a' << "ESTIMATOR_SENSOR_START seconds=" << duration_s
              << " rate_hz=200 motor_api=absent\n";

    bool success = true;
    std::int64_t previous_sample_ns = 0;
    for (std::size_t index = 0; index < record_count; ++index) {
        if (!sleep_until(release)) {
            success = false;
            break;
        }
        EstimatorRecord record;
        record.scheduled_ns = to_ns(release);
        record.raw = acquire(sensors, index + 1U);
        // Estimator::update requires the measured observation interval. Using
        // the nominal release period here would make prediction depend on
        // scheduler jitter differently from Python replay and production.
        const double dt_s = previous_sample_ns == 0
                                ? 0.005
                                : static_cast<double>(record.raw.timestamp_ns -
                                                      previous_sample_ns) *
                                      1e-9;
        previous_sample_ns = record.raw.timestamp_ns;
        record.estimate = estimator.update(record.raw, dt_s);
        record.covariance = estimator.covariance();
        record.pendulum_measurement_accepted =
            estimator.last_pendulum_measurement_accepted();
        record.rejected_pendulum_measurement_count =
            estimator.rejected_pendulum_measurement_count();
        record.pendulum_innovation_rad =
            estimator.last_pendulum_innovation_rad();
        record.pendulum_innovation_gate_rad =
            estimator.last_pendulum_innovation_gate_rad();
        record.consecutive_pendulum_rejections =
            estimator.consecutive_pendulum_rejection_count();
        record.pendulum_prediction_valid =
            estimator.pendulum_prediction_valid();
        record.pendulum_reacquisition_progress =
            estimator.pendulum_reacquisition_progress();
        record.completed_pendulum_reacquisitions =
            estimator.completed_pendulum_reacquisition_count();
        records.push_back(record);
        release = add_ns(release, period_ns);
    }
    success = sensors.cleanup() && success;
    if (!success || records.size() != record_count) {
        std::cerr << "estimator sensor acquisition failed records="
                  << records.size() << " expected=" << record_count << '\n';
        return EXIT_FAILURE;
    }

    std::cout << std::setprecision(17);
    for (const auto& record : records) {
        write_record(record);
    }
    std::cerr << '\a' << "ESTIMATOR_SENSOR_COMPLETE records=" << records.size()
              << " rejected="
              << estimator.rejected_pendulum_measurement_count() << '\n';
    return EXIT_SUCCESS;
}

} // namespace

/// Run sensor-only qualification; no accepted option can enable motor output.
int main(const int argc, char** argv)
{
    int duration_s = 0;
    if (!parse_duration(argc, argv, duration_s)) {
        std::cerr << "usage: " << argv[0] << " [--seconds 1..120]\n";
        return EXIT_FAILURE;
    }
    return run(duration_s);
}
