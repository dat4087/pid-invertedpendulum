#include <pidpendulum/supervisor_ipc.hpp>

// All code in this translation unit runs outside the 200 Hz control path.

#include <poll.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <sys/un.h>
#include <unistd.h>

#include <cerrno>
#include <charconv>
#include <cstring>
#include <iostream>
#include <sstream>
#include <utility>

namespace pidpendulum {
namespace {

constexpr std::size_t maximum_command_length = 256;
constexpr int poll_timeout_ms = 50;
constexpr suseconds_t receive_timeout_us = 200'000;

/// Return whether an accepted local peer has the daemon's effective UID.
bool peer_is_same_user(const int descriptor) noexcept
{
#if defined(__APPLE__)
    uid_t effective_user = 0;
    gid_t effective_group = 0;
    return getpeereid(descriptor, &effective_user, &effective_group) == 0 &&
           effective_user == geteuid();
#else
    struct ucred credentials {};
    socklen_t size = sizeof(credentials);
    return getsockopt(descriptor, SOL_SOCKET, SO_PEERCRED, &credentials, &size) ==
               0 &&
           credentials.uid == geteuid();
#endif
}

// Read one LF-terminated command into bounded storage. Empty, truncated,
// timed-out, and oversized input all return false without partial execution.
bool read_command(const int descriptor, std::string& command)
{
    command.clear();
    char byte = '\0';
    while (command.size() < maximum_command_length) {
        const ssize_t received = read(descriptor, &byte, 1);
        if (received == 0) {
            return false;
        }
        if (received < 0) {
            if (errno == EINTR) {
                continue;
            }
            return false;
        }
        if (byte == '\n') {
            return !command.empty();
        }
        if (byte != '\r') {
            command.push_back(byte);
        }
    }
    return false;
}

/// Send a complete newline-terminated response or stop after peer failure.
void write_response(const int descriptor, const std::string& response) noexcept
{
    const std::string line = response + "\n";
    std::size_t offset = 0;
    while (offset < line.size()) {
#if defined(__APPLE__)
        const ssize_t written =
            send(descriptor, line.data() + offset, line.size() - offset, 0);
#else
        const ssize_t written = send(descriptor, line.data() + offset,
                                     line.size() - offset, MSG_NOSIGNAL);
#endif
        if (written > 0) {
            offset += static_cast<std::size_t>(written);
        } else if (written < 0 && errno == EINTR) {
            continue;
        } else {
            return;
        }
    }
}

/// Require that no unexpected tokens follow a parsed command.
bool at_end(std::istringstream& stream)
{
    std::string extra;
    return !(stream >> extra);
}

/// Parse one unsigned decimal token without accepting signs or partial text.
bool read_u64(std::istringstream& stream, std::uint64_t& value)
{
    std::string token;
    if (!(stream >> token) || token.empty()) {
        return false;
    }
    const char* begin = token.data();
    const char* end = begin + token.size();
    const auto parsed = std::from_chars(begin, end, value, 10);
    return parsed.ec == std::errc {} && parsed.ptr == end;
}

/// Convert runtime state to stable protocol text.
const char* state_name(const RuntimeState state) noexcept
{
    switch (state) {
    case RuntimeState::boot:
        return "BOOT";
    case RuntimeState::disarmed:
        return "DISARMED";
    case RuntimeState::armed_manual:
        return "ARMED_MANUAL";
    case RuntimeState::fault:
        return "FAULT";
    case RuntimeState::shutdown:
        return "SHUTDOWN";
    }
    return "UNKNOWN";
}

} // namespace

SupervisorIpcServer::SupervisorIpcServer(
    SupervisorCommandMailbox& commands,
    SupervisorTelemetryExchange& telemetry, MonotonicClock& clock,
    SystemdNotifier& notifier, std::atomic<bool>& shutdown_requested,
    std::string socket_path)
    : commands_(commands), telemetry_(telemetry), clock_(clock),
      notifier_(notifier),
      shutdown_requested_(shutdown_requested),
      socket_path_(std::move(socket_path))
{
}

SupervisorIpcServer::~SupervisorIpcServer()
{
    close_socket();
}

bool SupervisorIpcServer::open_socket()
{
    sockaddr_un address {};
    if (socket_path_.empty() || socket_path_.size() >= sizeof(address.sun_path)) {
        return false;
    }
    struct stat existing {};
    if (lstat(socket_path_.c_str(), &existing) == 0) {
        if (!S_ISSOCK(existing.st_mode) || existing.st_uid != geteuid() ||
            unlink(socket_path_.c_str()) != 0) {
            return false;
        }
    } else if (errno != ENOENT) {
        return false;
    }

    descriptor_ = socket(AF_UNIX, SOCK_STREAM, 0);
    if (descriptor_ < 0) {
        return false;
    }
    address.sun_family = AF_UNIX;
    std::strncpy(address.sun_path, socket_path_.c_str(),
                 sizeof(address.sun_path) - 1);
    if (bind(descriptor_, reinterpret_cast<sockaddr*>(&address),
             sizeof(address)) != 0) {
        close_socket();
        return false;
    }
    owns_path_ = true;
    if (chmod(socket_path_.c_str(), 0660) != 0 || listen(descriptor_, 4) != 0) {
        close_socket();
        return false;
    }
    ready_.store(true);
    std::cout << "IPC_READY " << socket_path_ << '\n' << std::flush;
    return true;
}

void SupervisorIpcServer::close_socket() noexcept
{
    ready_.store(false);
    if (descriptor_ >= 0) {
        close(descriptor_);
        descriptor_ = -1;
    }
    if (owns_path_) {
        unlink(socket_path_.c_str());
        owns_path_ = false;
    }
}

std::string SupervisorIpcServer::status_response()
{
    SupervisorTelemetry telemetry {};
    if (!telemetry_.snapshot(telemetry)) {
        return "ERR status_unavailable";
    }
    std::ostringstream response;
    response << "OK protocol=1"
             << " state=" << state_name(telemetry.runtime_state)
             << " faults=" << static_cast<std::uint32_t>(telemetry.faults)
             << " configured=" << (telemetry.configured ? 1 : 0)
             << " generation=" << telemetry.lease_generation
             << " lease_expiry_ns=" << telemetry.lease_expiry_time_ns
             << " control_sequence=" << telemetry.timing.sequence
             << " release_ns=" << telemetry.timing.release_time_ns
             << " acquisition_ns=" << telemetry.timing.acquisition_time_ns
             << " execution_ns=" << telemetry.timing.execution_time_ns
             << " lateness_ns=" << telemetry.timing.lateness_ns
             << " skipped=" << telemetry.timing.skipped_periods
             << " requested_bridge="
             << static_cast<unsigned>(
                    telemetry.timing.requested_action.bridge_mode)
             << " requested_duty=" << telemetry.timing.requested_action.duty
             << " applied_bridge="
             << static_cast<unsigned>(telemetry.timing.applied_action.bridge_mode)
             << " applied_duty=" << telemetry.timing.applied_action.duty
             << " apply_ok=" << (telemetry.backend_apply_succeeded ? 1 : 0)
             << " realtime=" << (telemetry.realtime_scheduling ? 1 : 0)
             << " memory_locked=" << (telemetry.memory_locked ? 1 : 0);
    response << " raw_sequence=" << telemetry.raw_sample.sequence
             << " raw_validity="
             << static_cast<std::uint32_t>(telemetry.raw_sample.validity)
             << " arm_count=" << telemetry.raw_sample.arm_encoder_count
             << " pendulum_adc=" << telemetry.raw_sample.pendulum_adc_count
             << " battery_v=" << telemetry.raw_sample.battery_voltage_v
             << " state_validity="
             << static_cast<std::uint32_t>(telemetry.estimated_state.validity)
             << " arm_position_rad="
             << telemetry.estimated_state.arm_position_rad
             << " arm_velocity_rad_s="
             << telemetry.estimated_state.arm_velocity_rad_s
             << " pendulum_position_rad="
             << telemetry.estimated_state.pendulum_position_rad
             << " pendulum_velocity_rad_s="
             << telemetry.estimated_state.pendulum_velocity_rad_s
             << " estimator_primed=" << (telemetry.estimator_primed ? 1 : 0)
             << " recipe_complete=" << (telemetry.recipe_complete ? 1 : 0)
             << " recipe_aborted=" << (telemetry.recipe_aborted ? 1 : 0)
             << " elapsed_drive_s=" << telemetry.elapsed_drive_s;
    response << " controller_phase="
             << static_cast<unsigned>(telemetry.controller_phase)
             << " target_arm_position_rad="
             << telemetry.target_arm_position_rad
             << " target_arm_velocity_rad_s="
             << telemetry.target_arm_velocity_rad_s;
    return response.str();
}

std::string SupervisorIpcServer::handle_command(const std::string& command)
{
    std::istringstream stream(command);
    std::string protocol;
    std::string verb;
    if (!(stream >> protocol >> verb) || protocol != "PDP/1") {
        return "ERR protocol";
    }
    if (verb == "STATUS") {
        return at_end(stream) ? status_response() : "ERR syntax";
    }

    SupervisorCommand parsed {};
    if (verb == "CONFIGURE" && at_end(stream)) {
        parsed.type = SupervisorCommandType::configure;
    } else if (verb == "START" && read_u64(stream, parsed.generation) &&
               at_end(stream)) {
        parsed.type = SupervisorCommandType::start;
    } else if (verb == "RENEW" && read_u64(stream, parsed.generation) &&
               read_u64(stream, parsed.sequence) &&
               at_end(stream)) {
        parsed.type = SupervisorCommandType::renew;
    } else if (verb == "STOP" && at_end(stream)) {
        parsed.type = SupervisorCommandType::stop;
    } else if (verb == "RESET" && at_end(stream)) {
        parsed.type = SupervisorCommandType::reset_fault;
    } else if (verb == "SHUTDOWN" && at_end(stream)) {
        parsed.type = SupervisorCommandType::shutdown;
    } else {
        return "ERR syntax";
    }
    parsed.receipt_time_ns = clock_.now_ns();
    if (parsed.receipt_time_ns < 0) {
        return "ERR clock";
    }
    return commands_.publish(parsed) ? "OK queued" : "ERR busy";
}

bool SupervisorIpcServer::run()
{
    if (!open_socket()) {
        shutdown_requested_.store(true);
        return false;
    }
    std::uint64_t last_watchdog_sequence = 0;
    while (!shutdown_requested_.load()) {
        pollfd event {descriptor_, POLLIN, 0};
        const int result = poll(&event, 1, poll_timeout_ms);
        if (result < 0) {
            if (errno == EINTR) {
                continue;
            }
            shutdown_requested_.store(true);
            return false;
        }
        // Notify systemd only after observing a new control-thread publication.
        // A frozen control loop therefore stops service watchdog keepalives even
        // if IPC polling itself remains responsive.
        SupervisorTelemetry watchdog_telemetry {};
        if (notifier_.available() && telemetry_.snapshot(watchdog_telemetry) &&
            watchdog_telemetry.timing.sequence != 0 &&
            watchdog_telemetry.timing.sequence != last_watchdog_sequence) {
            if (notifier_.notify("WATCHDOG=1")) {
                last_watchdog_sequence =
                    watchdog_telemetry.timing.sequence;
            }
        }
        if (result == 0 || !(event.revents & POLLIN)) {
            continue;
        }
        const int client = accept(descriptor_, nullptr, nullptr);
        if (client < 0) {
            continue;
        }
        const timeval timeout {0, receive_timeout_us};
        setsockopt(client, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
#if defined(__APPLE__)
        const int no_sigpipe = 1;
        setsockopt(client, SOL_SOCKET, SO_NOSIGPIPE, &no_sigpipe,
                   sizeof(no_sigpipe));
#endif
        std::string command;
        if (!peer_is_same_user(client)) {
            write_response(client, "ERR peer");
        } else if (!read_command(client, command)) {
            write_response(client, "ERR framing");
        } else {
            write_response(client, handle_command(command));
        }
        close(client);
    }
    return true;
}

} // namespace pidpendulum
