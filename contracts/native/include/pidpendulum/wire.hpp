#pragma once

// Explicit version-1 little-endian encoders for cross-language fixtures and
// logs. These functions serialize fields, never padded C++ object memory.

#include <pidpendulum/contracts.hpp>

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>

namespace pidpendulum::wire {

constexpr std::size_t raw_sample_size = 44;
constexpr std::size_t estimated_state_size = 58;
constexpr std::size_t action_size = 12;

template <typename Integer, std::size_t Size>
void append_integer(std::array<std::uint8_t, Size>& output,
                    std::size_t& offset, const Integer value) noexcept
{
    using Unsigned = typename std::make_unsigned<Integer>::type;
    const auto bits = static_cast<Unsigned>(value);
    for (std::size_t index = 0; index < sizeof(Integer); ++index) {
        output[offset++] = static_cast<std::uint8_t>(
            (bits >> (index * 8U)) & static_cast<Unsigned>(0xffU));
    }
}

template <std::size_t Size>
void append_double(std::array<std::uint8_t, Size>& output,
                   std::size_t& offset, const double value) noexcept
{
    static_assert(sizeof(double) == sizeof(std::uint64_t),
                  "version-1 wire format requires IEEE-754 binary64");
    std::uint64_t bits = 0;
    std::memcpy(&bits, &value, sizeof(bits));
    append_integer(output, offset, bits);
}

template <typename Integer, std::size_t Size>
Integer read_integer(const std::array<std::uint8_t, Size>& input,
                     std::size_t& offset) noexcept
{
    using Unsigned = typename std::make_unsigned<Integer>::type;
    Unsigned bits = 0;
    for (std::size_t index = 0; index < sizeof(Integer); ++index) {
        bits |= static_cast<Unsigned>(input[offset++]) << (index * 8U);
    }
    return static_cast<Integer>(bits);
}

template <std::size_t Size>
double read_double(const std::array<std::uint8_t, Size>& input,
                   std::size_t& offset) noexcept
{
    const std::uint64_t bits = read_integer<std::uint64_t>(input, offset);
    double value = 0.0;
    std::memcpy(&value, &bits, sizeof(value));
    return value;
}

inline std::array<std::uint8_t, raw_sample_size>
encode(const RawSample& value) noexcept
{
    std::array<std::uint8_t, raw_sample_size> output {};
    std::size_t offset = 0;
    append_integer(output, offset, value.schema_version);
    append_integer(output, offset, static_cast<std::uint32_t>(value.validity));
    append_integer(output, offset, static_cast<std::uint32_t>(value.faults));
    append_integer(output, offset, value.sequence);
    append_integer(output, offset, value.timestamp_ns);
    append_integer(output, offset, value.arm_encoder_count);
    append_integer(output, offset, value.pendulum_adc_count);
    append_double(output, offset, value.battery_voltage_v);
    return output;
}

inline std::array<std::uint8_t, estimated_state_size>
encode(const EstimatedState& value) noexcept
{
    std::array<std::uint8_t, estimated_state_size> output {};
    std::size_t offset = 0;
    append_integer(output, offset, value.schema_version);
    append_integer(output, offset, static_cast<std::uint32_t>(value.validity));
    append_integer(output, offset, static_cast<std::uint32_t>(value.faults));
    append_integer(output, offset, value.sequence);
    append_integer(output, offset, value.timestamp_ns);
    append_double(output, offset, value.arm_position_rad);
    append_double(output, offset, value.pendulum_position_rad);
    append_double(output, offset, value.arm_velocity_rad_s);
    append_double(output, offset, value.pendulum_velocity_rad_s);
    return output;
}

inline std::array<std::uint8_t, action_size>
encode(const Action& value) noexcept
{
    std::array<std::uint8_t, action_size> output {};
    std::size_t offset = 0;
    append_integer(output, offset, value.schema_version);
    append_integer(output, offset, static_cast<std::uint8_t>(value.bridge_mode));
    append_double(output, offset, value.duty);
    append_integer(output, offset,
                   static_cast<std::uint8_t>(value.diagnostic_led_on));
    return output;
}

// Decoders return false for an unsupported schema version. Fixed-size arrays
// make truncated or oversized payloads impossible at this boundary.
inline bool decode(const std::array<std::uint8_t, raw_sample_size>& input,
                   RawSample& value) noexcept
{
    std::size_t offset = 0;
    RawSample decoded;
    decoded.schema_version = read_integer<std::uint16_t>(input, offset);
    if (decoded.schema_version != contract_schema_version) {
        return false;
    }
    decoded.validity =
        static_cast<Validity>(read_integer<std::uint32_t>(input, offset));
    decoded.faults =
        static_cast<Fault>(read_integer<std::uint32_t>(input, offset));
    decoded.sequence = read_integer<std::uint64_t>(input, offset);
    decoded.timestamp_ns = read_integer<std::int64_t>(input, offset);
    decoded.arm_encoder_count = read_integer<std::int64_t>(input, offset);
    decoded.pendulum_adc_count = read_integer<std::uint16_t>(input, offset);
    decoded.battery_voltage_v = read_double(input, offset);
    value = decoded;
    return true;
}

inline bool decode(const std::array<std::uint8_t, estimated_state_size>& input,
                   EstimatedState& value) noexcept
{
    std::size_t offset = 0;
    EstimatedState decoded;
    decoded.schema_version = read_integer<std::uint16_t>(input, offset);
    if (decoded.schema_version != contract_schema_version) {
        return false;
    }
    decoded.validity =
        static_cast<Validity>(read_integer<std::uint32_t>(input, offset));
    decoded.faults =
        static_cast<Fault>(read_integer<std::uint32_t>(input, offset));
    decoded.sequence = read_integer<std::uint64_t>(input, offset);
    decoded.timestamp_ns = read_integer<std::int64_t>(input, offset);
    decoded.arm_position_rad = read_double(input, offset);
    decoded.pendulum_position_rad = read_double(input, offset);
    decoded.arm_velocity_rad_s = read_double(input, offset);
    decoded.pendulum_velocity_rad_s = read_double(input, offset);
    value = decoded;
    return true;
}

inline bool decode(const std::array<std::uint8_t, action_size>& input,
                   Action& value) noexcept
{
    std::size_t offset = 0;
    Action decoded;
    decoded.schema_version = read_integer<std::uint16_t>(input, offset);
    if (decoded.schema_version != contract_schema_version) {
        return false;
    }
    const auto bridge_value = read_integer<std::uint8_t>(input, offset);
    if (bridge_value > static_cast<std::uint8_t>(BridgeMode::drive)) {
        return false;
    }
    decoded.bridge_mode = static_cast<BridgeMode>(bridge_value);
    decoded.duty = read_double(input, offset);
    if (!std::isfinite(decoded.duty) || decoded.duty < -1.0 ||
        decoded.duty > 1.0) {
        return false;
    }
    const auto led_value = read_integer<std::uint8_t>(input, offset);
    if (led_value > 1U) {
        return false;
    }
    decoded.diagnostic_led_on = led_value != 0U;
    value = decoded;
    return true;
}

} // namespace pidpendulum::wire
