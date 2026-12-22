#include <pidpendulum/characterization_backend.hpp>

#include <rc/adc.h>

#include <fcntl.h>
#include <time.h>
#include <unistd.h>

#include <charconv>
#include <cerrno>
#include <cstddef>

namespace pidpendulum {

BlueCharacterizationSensorApi::BlueCharacterizationSensorApi(
    const char* eqep_position_path) noexcept
    : eqep_position_path_(eqep_position_path)
{
}

BlueCharacterizationSensorApi::~BlueCharacterizationSensorApi() { cleanup(); }

bool BlueCharacterizationSensorApi::initialize() noexcept
{
    if (eqep_position_path_ == nullptr || eqep_descriptor_ >= 0 ||
        adc_initialized_) {
        return false;
    }
    eqep_descriptor_ = open(eqep_position_path_, O_RDONLY | O_CLOEXEC);
    if (eqep_descriptor_ < 0) {
        return false;
    }
    if (rc_adc_init() != 0) {
        close(eqep_descriptor_);
        eqep_descriptor_ = -1;
        return false;
    }
    adc_initialized_ = true;
    return true;
}

bool BlueCharacterizationSensorApi::cleanup() noexcept
{
    bool success = true;
    if (adc_initialized_) {
        success = rc_adc_cleanup() == 0;
        adc_initialized_ = false;
    }
    if (eqep_descriptor_ >= 0) {
        success = close(eqep_descriptor_) == 0 && success;
        eqep_descriptor_ = -1;
    }
    return success;
}

bool BlueCharacterizationSensorApi::read_arm_count(
    std::int64_t& count) noexcept
{
    if (eqep_descriptor_ < 0 || lseek(eqep_descriptor_, 0, SEEK_SET) < 0) {
        return false;
    }
    char buffer[48] {};
    const ssize_t size = read(eqep_descriptor_, buffer, sizeof(buffer) - 1U);
    if (size <= 0) {
        return false;
    }
    const char* begin = buffer;
    const char* end = buffer + size;
    while (end > begin &&
           (end[-1] == '\n' || end[-1] == '\r' || end[-1] == ' ')) {
        --end;
    }
    std::int64_t parsed = 0;
    const auto result = std::from_chars(begin, end, parsed, 10);
    if (result.ec != std::errc {} || result.ptr != end) {
        return false;
    }
    count = parsed;
    return true;
}

bool BlueCharacterizationSensorApi::read_pendulum_adc(
    std::uint16_t& count) noexcept
{
    if (!adc_initialized_) {
        return false;
    }
    const int result = rc_adc_read_raw(0);
    if (result < 0 || result > 4095) {
        return false;
    }
    count = static_cast<std::uint16_t>(result);
    return true;
}

bool BlueCharacterizationSensorApi::read_battery_voltage(
    double& voltage_v) noexcept
{
    if (!adc_initialized_) {
        return false;
    }
    const double result = rc_adc_batt();
    if (!std::isfinite(result) || result < 0.0) {
        return false;
    }
    voltage_v = result;
    return true;
}

std::int64_t BlueCharacterizationSensorApi::monotonic_time_ns() noexcept
{
    timespec now {};
    if (clock_gettime(CLOCK_MONOTONIC, &now) != 0) {
        return -1;
    }
    return static_cast<std::int64_t>(now.tv_sec) * 1'000'000'000LL +
           static_cast<std::int64_t>(now.tv_nsec);
}

} // namespace pidpendulum
