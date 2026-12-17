#include <pidpendulum/contracts.hpp>
#include <pidpendulum/interfaces.hpp>
#include <pidpendulum/wire.hpp>

#include <array>
#include <cassert>
#include <cstddef>
#include <cstdint>

int main()
{
    using namespace pidpendulum;

    // Enum widths and version are part of the cross-language schema. An
    // intentional change must update Python fixtures and bump the version.
    static_assert(contract_schema_version == 1);
    static_assert(sizeof(BridgeMode) == sizeof(std::uint8_t));
    static_assert(sizeof(Validity) == sizeof(std::uint32_t));
    static_assert(sizeof(Fault) == sizeof(std::uint32_t));
    // Ordering assertions detect accidental source-layout changes without
    // claiming that padded C++ object memory is itself a wire representation.
    static_assert(offsetof(RawSample, schema_version) < offsetof(RawSample, validity));
    static_assert(offsetof(RawSample, validity) < offsetof(RawSample, faults));
    static_assert(offsetof(RawSample, faults) < offsetof(RawSample, sequence));
    static_assert(offsetof(RawSample, sequence) < offsetof(RawSample, timestamp_ns));
    static_assert(offsetof(Action, schema_version) < offsetof(Action, bridge_mode));
    static_assert(offsetof(Action, bridge_mode) < offsetof(Action, duty));

    // Masks must compose without making unrelated unavailable channels valid.
    const auto valid = Validity::arm_encoder | Validity::battery_voltage;
    assert(has_validity(valid, Validity::arm_encoder));
    assert(!has_validity(valid, Validity::pendulum_adc));
    assert(has_capability(Capability::diagnostic_led,
                          Capability::diagnostic_led));
    assert(!has_capability(Capability::diagnostic_led, Capability::motor));

    // Value initialization is deliberately safe: observations are invalid and
    // actuator output is STANDBY with zero duty.
    const RawSample sample;
    const EstimatedState state;
    const Action action;
    assert(sample.schema_version == contract_schema_version);
    assert(state.schema_version == contract_schema_version);
    assert(action.schema_version == contract_schema_version);
    assert(action.bridge_mode == BridgeMode::standby);
    assert(action.duty == 0.0);

    // This byte sequence is also asserted by the Python test, proving that
    // both languages independently encode identical widths, order, signs, and
    // little-endian floating-point representation.
    RawSample golden;
    golden.validity = Validity::arm_encoder;
    golden.sequence = 1;
    golden.timestamp_ns = 2;
    golden.arm_encoder_count = -3;
    golden.pendulum_adc_count = 4;
    constexpr std::array<std::uint8_t, wire::raw_sample_size> expected {{
        0x01, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0xfd, 0xff, 0xff, 0xff, 0xff, 0xff,
        0xff, 0xff, 0x04, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    }};
    assert(wire::encode(golden) == expected);
    RawSample decoded;
    assert(wire::decode(expected, decoded));
    assert(decoded.schema_version == golden.schema_version);
    assert(decoded.validity == golden.validity);
    assert(decoded.faults == golden.faults);
    assert(decoded.sequence == golden.sequence);
    assert(decoded.timestamp_ns == golden.timestamp_ns);
    assert(decoded.arm_encoder_count == golden.arm_encoder_count);
    assert(decoded.pendulum_adc_count == golden.pendulum_adc_count);
    assert(decoded.battery_voltage_v == golden.battery_voltage_v);

    auto unsupported = expected;
    unsupported[0] = 0x02;
    assert(!wire::decode(unsupported, decoded));

    Action drive;
    drive.bridge_mode = BridgeMode::drive;
    drive.duty = -0.25;
    drive.diagnostic_led_on = true;
    constexpr std::array<std::uint8_t, wire::action_size> expected_action {{
        0x01, 0x00, 0x03, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0xd0, 0xbf, 0x01,
    }};
    assert(wire::encode(drive) == expected_action);
    Action decoded_action;
    assert(wire::decode(expected_action, decoded_action));
    assert(decoded_action.bridge_mode == BridgeMode::drive);
    assert(decoded_action.duty == -0.25);
    assert(decoded_action.diagnostic_led_on);

    // The dry-run/LED backend cannot be admitted to a motor experiment even
    // though it can satisfy a diagnostic-only experiment.
    const ExperimentRequirements led_only{Capability::diagnostic_led};
    const ExperimentRequirements motor_test{
        Capability::motor | Capability::arm_encoder};
    assert(admits_experiment(Capability::diagnostic_led, led_only));
    assert(!admits_experiment(Capability::diagnostic_led, motor_test));
    return 0;
}
