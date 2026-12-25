#include <pidpendulum/characterization_backend.hpp>
#include <pidpendulum/runtime_engine.hpp>

#include <cassert>
#include <cmath>

namespace {

using namespace pidpendulum;

/// Minimal successful motor double with observable duty and standby requests.
class FakeMotorApi final : public MotorDriverApi {
public:
    int initialize() noexcept override { return 0; }
    int cleanup() noexcept override { return 0; }
    int set_standby(const int enabled) noexcept override
    {
        standby = enabled;
        return 0;
    }
    int set_duty(int, const double value) noexcept override
    {
        duty = value;
        return 0;
    }
    int free_spin(int) noexcept override { return 0; }
    int brake(int) noexcept override { return 0; }

    int standby = -1;
    double duty = 0.0;
};

/// Deterministic sensor double supporting voltage and channel-failure cases.
class FakeSensorApi final : public CharacterizationSensorApi {
public:
    bool initialize() noexcept override
    {
        initialized = initialize_result;
        return initialize_result;
    }
    bool cleanup() noexcept override
    {
        initialized = false;
        return true;
    }
    bool read_arm_count(std::int64_t& output) noexcept override
    {
        output = arm_count;
        return arm_valid;
    }
    bool read_pendulum_adc(std::uint16_t& output) noexcept override
    {
        output = pendulum_count;
        return pendulum_valid;
    }
    bool read_battery_voltage(double& output) noexcept override
    {
        output = battery_voltage;
        return battery_valid;
    }
    std::int64_t monotonic_time_ns() noexcept override { return timestamp_ns; }

    bool initialize_result = true;
    bool initialized = false;
    bool arm_valid = true;
    bool pendulum_valid = true;
    bool battery_valid = true;
    std::int64_t arm_count = 100;
    std::uint16_t pendulum_count = 1806;
    double battery_voltage = 7.9;
    std::int64_t timestamp_ns = 1'000'000;
};

/// Construct a signed DRIVE request for backend voltage-interlock tests.
Action drive(const double duty)
{
    Action result {};
    result.bridge_mode = BridgeMode::drive;
    result.duty = duty;
    return result;
}

/// Complete-state estimator double for motor-disabled runtime composition.
class CompleteEstimator final : public Estimator {
public:
    /// Stateless test estimation requires no reset work.
    void reset() noexcept override { }

    /// Preserve sample identity while declaring finite stationary SI state.
    EstimatedState update(const RawSample& sample, double) noexcept override
    {
        EstimatedState state {};
        state.sequence = sample.sequence;
        state.timestamp_ns = sample.timestamp_ns;
        state.validity = Validity::arm_position | Validity::pendulum_position |
                         Validity::arm_velocity | Validity::pendulum_velocity;
        return state;
    }
};

// A complete acquisition must preserve physical readings and authorize DRIVE
// only after the same backend has observed an in-range battery voltage.
void test_complete_sample_authorizes_drive_after_acquisition()
{
    FakeMotorApi motor_api;
    BlueMotorBackend motor(motor_api);
    FakeSensorApi sensors;
    BlueCharacterizationBackend backend(
        motor, sensors, CharacterizationBackendConfig {6.5, 8.5});
    assert(backend.initialize());
    assert(!backend.apply(drive(0.05)));
    const RawSample sample = backend.acquire();
    assert(sample.faults == Fault::none);
    assert(has_validity(sample.validity, Validity::arm_encoder));
    assert(has_validity(sample.validity, Validity::pendulum_adc));
    assert(has_validity(sample.validity, Validity::battery_voltage));
    assert(sample.arm_encoder_count == 100);
    assert(sample.pendulum_adc_count == 1806);
    assert(std::abs(sample.battery_voltage_v - 7.9) < 1e-12);
    assert(backend.apply(drive(0.05)));
    assert(std::abs(motor_api.duty - 0.05) < 1e-12);
    assert(backend.shutdown());
}

// Undervoltage and any missing channel must set an upstream fault and block
// DRIVE while retaining STANDBY authority for deterministic cleanup.
void test_invalid_or_undervoltage_sample_blocks_drive()
{
    FakeMotorApi motor_api;
    BlueMotorBackend motor(motor_api);
    FakeSensorApi sensors;
    sensors.battery_voltage = 6.0;
    sensors.pendulum_valid = false;
    BlueCharacterizationBackend backend(
        motor, sensors, CharacterizationBackendConfig {6.5, 8.5});
    assert(backend.initialize());
    const RawSample sample = backend.acquire();
    assert(has_fault(sample.faults, Fault::sensor_invalid));
    assert(!has_validity(sample.validity, Validity::pendulum_adc));
    assert(!backend.apply(drive(-0.05)));
    assert(motor_api.standby == 1);
    assert(backend.apply(safe_action()));
    backend.shutdown();
}

// After an in-range sample has authorized DRIVE, tolerate one isolated battery
// ADC excursion but trip on the second consecutive violation (10 ms at 200 Hz).
void test_battery_transient_requires_two_consecutive_bad_samples()
{
    FakeMotorApi motor_api;
    BlueMotorBackend motor(motor_api);
    FakeSensorApi sensors;
    BlueCharacterizationBackend backend(
        motor, sensors, CharacterizationBackendConfig {6.5, 8.5, 2});
    assert(backend.initialize());
    assert(backend.acquire().faults == Fault::none);

    sensors.battery_voltage = 8.8;
    const RawSample transient = backend.acquire();
    assert(transient.faults == Fault::none);
    assert(backend.apply(drive(0.05)));

    const RawSample sustained = backend.acquire();
    assert(has_fault(sustained.faults, Fault::sensor_invalid));
    assert(!backend.apply(drive(0.05)));
    assert(motor_api.standby == 1);
    backend.shutdown();
}

// The effective-v2 recipe's observed 8.69 V regenerative peak must remain
// authorized below its reviewed 9.0 V ceiling, while a sustained true
// overvoltage still trips on the second release.
void test_v2_regenerative_voltage_envelope()
{
    FakeMotorApi motor_api;
    BlueMotorBackend motor(motor_api);
    FakeSensorApi sensors;
    BlueCharacterizationBackend backend(
        motor, sensors, CharacterizationBackendConfig {6.5, 9.0, 2});
    assert(backend.initialize());
    assert(backend.acquire().faults == Fault::none);
    sensors.battery_voltage = 8.69;
    assert(backend.acquire().faults == Fault::none);
    assert(backend.apply(drive(0.05)));
    sensors.battery_voltage = 9.1;
    assert(backend.acquire().faults == Fault::none);
    assert(has_fault(backend.acquire().faults, Fault::sensor_invalid));
    assert(!backend.apply(drive(0.05)));
    backend.shutdown();
}

// DisabledController plus a zero-authority limiter must keep the initialized
// physical backend in global STANDBY throughout an otherwise armed release.
void test_disabled_runtime_can_only_apply_standby()
{
    FakeMotorApi motor_api;
    BlueMotorBackend motor(motor_api);
    FakeSensorApi sensors;
    BlueCharacterizationBackend backend(
        motor, sensors, CharacterizationBackendConfig {6.5, 8.5, 2});
    assert(backend.initialize());
    CompleteEstimator estimator;
    DisabledController controller;
    StateSafetySupervisor safety;
    DutyOutputLimiter limiter(OutputLimits {0.0, 0.0});
    ModeManager mode;
    RuntimeEngine engine(backend, estimator, controller, safety, limiter, mode);
    assert(mode.complete_boot(true));
    assert(engine.reset_while_disarmed());
    assert(mode.arm_manual(true));
    const RuntimeStepResult result = engine.step(RuntimeHealth {}, 0.005);
    assert(result.primary_apply_succeeded);
    assert(result.requested_action.bridge_mode == BridgeMode::standby);
    assert(result.applied_action.bridge_mode == BridgeMode::standby);
    assert(result.applied_action.duty == 0.0);
    assert(motor_api.standby == 1);
    assert(motor_api.duty == 0.0);
    assert(backend.shutdown());
}

// The first encoder sample establishes an arbitrary relative zero without a
// fabricated velocity; the next sample produces filtered SI position and rate.
void test_arm_estimator_requires_two_valid_samples_for_velocity()
{
    ArmCharacterizationEstimator estimator(1080.0, 8.0);
    RawSample first {};
    first.sequence = 1;
    first.arm_encoder_count = 500;
    first.validity = Validity::arm_encoder;
    EstimatedState state = estimator.update(first, 0.005);
    assert(has_validity(state.validity, Validity::arm_position));
    assert(!has_validity(state.validity, Validity::arm_velocity));
    assert(state.arm_position_rad == 0.0);

    RawSample second = first;
    second.sequence = 2;
    second.arm_encoder_count = 501;
    state = estimator.update(second, 0.005);
    assert(has_validity(state.validity, Validity::arm_velocity));
    assert(std::abs(state.arm_position_rad - 2.0 * std::acos(-1.0) / 1080.0) <
           1e-12);
    assert(state.arm_velocity_rad_s > 0.0);
}

} // namespace

/// Run sensor/battery interlock cases without accessing target hardware.
int main()
{
    test_complete_sample_authorizes_drive_after_acquisition();
    test_invalid_or_undervoltage_sample_blocks_drive();
    test_battery_transient_requires_two_consecutive_bad_samples();
    test_v2_regenerative_voltage_envelope();
    test_disabled_runtime_can_only_apply_standby();
    test_arm_estimator_requires_two_valid_samples_for_velocity();
    return 0;
}
