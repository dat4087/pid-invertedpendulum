#include <pidpendulum/process_runtime.hpp>

// Startup parsing and POSIX process facilities are isolated from the portable
// controller core and the armed control step.

#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <cerrno>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <fcntl.h>
#include <limits>
#include <string>

namespace pidpendulum {
namespace {

constexpr std::uint16_t runtime_schema_version = 1;
constexpr std::size_t prefault_bytes = 64U * 1024U;
constexpr std::size_t page_bytes = 4096U;
constexpr std::size_t maximum_notify_message = 512U;

/// Remove surrounding ASCII whitespace from one configuration token.
std::string trim(const std::string& value)
{
    const std::size_t first = value.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) {
        return {};
    }
    const std::size_t last = value.find_last_not_of(" \t\r\n");
    return value.substr(first, last - first + 1U);
}

/// Parse a complete signed decimal integer without suffixes or coercion.
bool parse_i64(const std::string& text, std::int64_t& result) noexcept
{
    const char* begin = text.data();
    const char* end = begin + text.size();
    const auto parsed = std::from_chars(begin, end, result, 10);
    return parsed.ec == std::errc {} && parsed.ptr == end;
}

/// Parse a complete unsigned decimal integer without signs or coercion.
bool parse_u64(const std::string& text, std::uint64_t& result) noexcept
{
    if (text.empty() || text.front() == '-' || text.front() == '+') {
        return false;
    }
    const char* begin = text.data();
    const char* end = begin + text.size();
    const auto parsed = std::from_chars(begin, end, result, 10);
    return parsed.ec == std::errc {} && parsed.ptr == end;
}

/// Parse one complete finite decimal floating-point token without units.
bool parse_double(const std::string& text, double& result) noexcept
{
    // strtod is used instead of floating-point from_chars because the Blue's
    // older libstdc++ does not implement the latter consistently. Reject range
    // errors and require the parser to consume the complete trimmed token.
    if (text.empty()) {
        return false;
    }
    errno = 0;
    char* end = nullptr;
    result = std::strtod(text.c_str(), &end);
    return errno != ERANGE && end == text.c_str() + text.size() &&
           std::isfinite(result);
}

/// Accept only canonical lowercase booleans used by committed profiles.
bool parse_bool(const std::string& text, bool& result) noexcept
{
    if (text == "true") {
        result = true;
        return true;
    }
    if (text == "false") {
        result = false;
        return true;
    }
    return false;
}

/// Touch one byte per page of the current thread stack before periodic work.
void prefault_current_stack() noexcept
{
    volatile unsigned char stack[prefault_bytes] {};
    for (std::size_t offset = 0; offset < prefault_bytes;
         offset += page_bytes) {
        stack[offset] = 0;
    }
}

} // namespace

bool load_runtime_process_config(const std::string& path,
                                 RuntimeProcessConfig& config) noexcept
{
    try {
        std::ifstream stream(path);
        if (!stream) {
            return false;
        }
        RuntimeProcessConfig parsed {};
        std::uint32_t fields = 0;
        constexpr std::uint32_t all_fields = (1U << 16U) - 1U;
        std::string line;
        while (std::getline(stream, line)) {
            const std::string content = trim(line);
            if (content.empty() || content.front() == '#') {
                continue;
            }
            const std::size_t separator = content.find(':');
            if (separator == std::string::npos ||
                content.find(':', separator + 1U) != std::string::npos) {
                return false;
            }
            const std::string key = trim(content.substr(0, separator));
            const std::string value = trim(content.substr(separator + 1U));
            std::uint32_t bit = 0;
            std::int64_t signed_value = 0;
            std::uint64_t unsigned_value = 0;
            if (key == "schema_version" && parse_i64(value, signed_value) &&
                signed_value == runtime_schema_version) {
                parsed.schema_version = static_cast<std::uint16_t>(signed_value);
                bit = 1U << 0U;
            } else if (key == "runtime_id" && !value.empty()) {
                parsed.runtime_id = value;
                bit = 1U << 1U;
            } else if (key == "motor_polarity" &&
                       parse_i64(value, signed_value) &&
                       (signed_value == -1 || signed_value == 1)) {
                parsed.motor_polarity = static_cast<int>(signed_value);
                bit = 1U << 14U;
            } else if (key == "control_period_ns" &&
                       parse_i64(value, parsed.control_period_ns)) {
                bit = 1U << 2U;
            } else if (key == "deadline_tolerance_ns" &&
                       parse_i64(value, parsed.deadline_tolerance_ns)) {
                bit = 1U << 3U;
            } else if (key == "lease_duration_ns" &&
                       parse_i64(value, parsed.lease_duration_ns)) {
                bit = 1U << 4U;
            } else if (key == "lease_renewal_period_ns" &&
                       parse_i64(value, parsed.lease_renewal_period_ns)) {
                bit = 1U << 5U;
            } else if (key == "socket_path" && !value.empty()) {
                parsed.socket_path = value;
                bit = 1U << 6U;
            } else if (key == "owner_lock_path" && !value.empty()) {
                parsed.owner_lock_path = value;
                bit = 1U << 7U;
            } else if (key == "fault_bridge_mode" && value == "standby") {
                parsed.fault_bridge_mode = BridgeMode::standby;
                bit = 1U << 8U;
            } else if (key == "fault_bridge_mode" && value == "coast") {
                parsed.fault_bridge_mode = BridgeMode::coast;
                bit = 1U << 8U;
            } else if (key == "fault_bridge_mode" && value == "brake") {
                parsed.fault_bridge_mode = BridgeMode::brake;
                bit = 1U << 8U;
            } else if (key == "maximum_pendulum_velocity_rad_s" &&
                       parse_double(
                           value,
                           parsed.maximum_pendulum_velocity_rad_s)) {
                bit = 1U << 15U;
            } else if (key == "require_realtime" &&
                       parse_bool(value, parsed.require_realtime)) {
                bit = 1U << 9U;
            } else if (key == "lock_memory" &&
                       parse_bool(value, parsed.lock_memory)) {
                bit = 1U << 10U;
            } else if (key == "prefault_stack" &&
                       parse_bool(value, parsed.prefault_stack)) {
                bit = 1U << 11U;
            } else if (key == "realtime_priority" &&
                       parse_i64(value, signed_value) &&
                       signed_value >= std::numeric_limits<int>::min() &&
                       signed_value <= std::numeric_limits<int>::max()) {
                parsed.realtime_priority = static_cast<int>(signed_value);
                bit = 1U << 12U;
            } else if (key == "maximum_ticks" &&
                       parse_u64(value, unsigned_value)) {
                parsed.maximum_ticks = unsigned_value;
                bit = 1U << 13U;
            } else {
                return false;
            }
            if ((fields & bit) != 0U) {
                return false;
            }
            fields |= bit;
        }
        if (fields != all_fields || parsed.control_period_ns < 1'000'000 ||
            parsed.deadline_tolerance_ns < 0 || parsed.lease_duration_ns <= 0 ||
            parsed.lease_renewal_period_ns <= 0 ||
            parsed.lease_renewal_period_ns >= parsed.lease_duration_ns ||
            parsed.socket_path.size() > 100U ||
            parsed.maximum_pendulum_velocity_rad_s <= 0.0 ||
            parsed.maximum_pendulum_velocity_rad_s > 27.0 ||
            parsed.realtime_priority < 1 || parsed.realtime_priority > 99 ||
            parsed.maximum_ticks > 1'000'000U) {
            return false;
        }
        config = parsed;
        return true;
    } catch (...) {
        return false;
    }
}

bool configure_realtime_process(const RuntimeProcessConfig& config,
                                RealtimeSetupStatus& status) noexcept
{
    status = RealtimeSetupStatus {};
    if (config.lock_memory) {
        if (mlockall(MCL_CURRENT | MCL_FUTURE) == 0) {
            status.memory_locked = true;
        } else {
            status.memory_error = errno;
        }
    }
    if (config.prefault_stack) {
        prefault_current_stack();
        status.stack_prefaulted = true;
    }
    int scheduling_result = EINVAL;
    if (config.realtime_priority >= 1 && config.realtime_priority <= 99) {
        sched_param parameters {};
        parameters.sched_priority = config.realtime_priority;
        scheduling_result =
            pthread_setschedparam(pthread_self(), SCHED_FIFO, &parameters);
    }
    if (scheduling_result == 0) {
        status.scheduling_enabled = true;
    } else {
        status.scheduling_error = scheduling_result;
    }
    return !config.require_realtime ||
           (status.scheduling_enabled &&
            (!config.lock_memory || status.memory_locked) &&
            (!config.prefault_stack || status.stack_prefaulted));
}

SystemdNotifier::SystemdNotifier() noexcept
{
    const char* endpoint = std::getenv("NOTIFY_SOCKET");
    if (endpoint != nullptr) {
        try {
            socket_path_ = endpoint;
        } catch (...) {
            socket_path_.clear();
        }
    }
}

bool SystemdNotifier::notify(const char* message) const noexcept
{
    if (socket_path_.empty() || message == nullptr) {
        return false;
    }
    const std::size_t message_size = std::strlen(message);
    if (message_size == 0 || message_size > maximum_notify_message) {
        return false;
    }
    sockaddr_un address {};
    address.sun_family = AF_UNIX;
    const bool abstract = socket_path_.front() == '@';
    const std::size_t path_size = socket_path_.size();
    if (path_size >= sizeof(address.sun_path)) {
        return false;
    }
    if (abstract) {
        address.sun_path[0] = '\0';
        std::memcpy(address.sun_path + 1, socket_path_.data() + 1,
                    path_size - 1U);
    } else {
        std::memcpy(address.sun_path, socket_path_.data(), path_size);
        address.sun_path[path_size] = '\0';
    }
#if defined(__APPLE__)
    const int descriptor = socket(AF_UNIX, SOCK_DGRAM, 0);
#else
    const int descriptor = socket(AF_UNIX, SOCK_DGRAM | SOCK_CLOEXEC, 0);
#endif
    if (descriptor < 0) {
        return false;
    }
#if defined(__APPLE__)
    if (fcntl(descriptor, F_SETFD, FD_CLOEXEC) != 0) {
        close(descriptor);
        return false;
    }
#endif
    const socklen_t address_size = static_cast<socklen_t>(
        offsetof(sockaddr_un, sun_path) + path_size + (abstract ? 0U : 1U));
#if defined(__APPLE__)
    const int no_sigpipe = 1;
    setsockopt(descriptor, SOL_SOCKET, SO_NOSIGPIPE, &no_sigpipe,
               sizeof(no_sigpipe));
    const ssize_t sent = sendto(descriptor, message, message_size, 0,
                                reinterpret_cast<sockaddr*>(&address),
                                address_size);
#else
    const ssize_t sent = sendto(descriptor, message, message_size, MSG_NOSIGNAL,
                                reinterpret_cast<sockaddr*>(&address),
                                address_size);
#endif
    close(descriptor);
    return sent == static_cast<ssize_t>(message_size);
}

} // namespace pidpendulum
