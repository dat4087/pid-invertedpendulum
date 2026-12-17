#include "ipc_server.hpp"

#include <poll.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <sys/un.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <iostream>
#include <sstream>
#include <utility>

namespace control_loop_hello {
namespace {

constexpr std::size_t maximum_command_length = 128;
constexpr int poll_timeout_ms = 100;

std::string read_command(const int client)
{
    std::string command;
    char byte = '\0';
    while (command.size() < maximum_command_length) {
        const ssize_t received = read(client, &byte, 1);
        if (received == 0) {
            break;
        }
        if (received < 0) {
            if (errno == EINTR) {
                continue;
            }
            return {};
        }
        if (byte == '\n') {
            return command;
        }
        if (byte != '\r') {
            command.push_back(byte);
        }
    }
    return command.size() == maximum_command_length ? std::string{} : command;
}

void write_response(const int client, const std::string& response)
{
    const std::string line = response + "\n";
    std::size_t written = 0;
    while (written < line.size()) {
        const ssize_t result =
            write(client, line.data() + written, line.size() - written);
        if (result > 0) {
            written += static_cast<std::size_t>(result);
        } else if (result < 0 && errno == EINTR) {
            continue;
        } else {
            return;
        }
    }
}

} // namespace

IpcServer::IpcServer(CommandMailbox& commands, const TelemetryStore& telemetry,
                     std::string socket_path)
    : commands_(commands), telemetry_(telemetry),
      socket_path_(std::move(socket_path))
{
}

IpcServer::~IpcServer()
{
    close_socket();
}

bool IpcServer::open_socket()
{
    sockaddr_un address {};
    if (socket_path_.size() >= sizeof(address.sun_path)) {
        std::cerr << "Socket path is too long\n";
        return false;
    }

    struct stat existing_path {};
    if (lstat(socket_path_.c_str(), &existing_path) == 0) {
        if (!S_ISSOCK(existing_path.st_mode)) {
            std::cerr << "Refusing to replace a non-socket path\n";
            return false;
        }
        if (unlink(socket_path_.c_str()) != 0) {
            std::cerr << "Failed to remove stale socket: "
                      << std::strerror(errno) << '\n';
            return false;
        }
    } else if (errno != ENOENT) {
        std::cerr << "Failed to inspect socket path: " << std::strerror(errno)
                  << '\n';
        return false;
    }

    descriptor_ = socket(AF_UNIX, SOCK_STREAM, 0);
    if (descriptor_ < 0) {
        std::cerr << "Failed to create socket: " << std::strerror(errno) << '\n';
        return false;
    }

    address.sun_family = AF_UNIX;
    std::strncpy(address.sun_path, socket_path_.c_str(),
                 sizeof(address.sun_path) - 1);
    if (bind(descriptor_, reinterpret_cast<sockaddr*>(&address),
             sizeof(address)) != 0) {
        std::cerr << "Failed to bind socket: " << std::strerror(errno) << '\n';
        return false;
    }
    owns_path_ = true;

    if (listen(descriptor_, 4) != 0) {
        std::cerr << "Failed to listen on socket: " << std::strerror(errno)
                  << '\n';
        return false;
    }

    std::cout << "IPC_READY " << socket_path_ << '\n' << std::flush;
    return true;
}

void IpcServer::close_socket()
{
    if (descriptor_ >= 0) {
        close(descriptor_);
        descriptor_ = -1;
    }
    if (owns_path_) {
        unlink(socket_path_.c_str());
        owns_path_ = false;
    }
}

std::string IpcServer::status_response() const
{
    const Telemetry status = telemetry_.snapshot();
    std::ostringstream response;
    response << "OK"
             << " protocol=1"
             << " state=" << to_string(status.state)
             << " reason=" << to_string(status.reason)
             << " sequence=" << status.sequence
             << " ticks=" << status.tick_count
             << " period_us=" << control_period_ns / 1'000
             << " missed=" << status.missed_deadlines
             << " max_late_us=" << status.maximum_lateness_ns / 1'000
             << " realtime=" << (status.realtime_scheduling ? 1 : 0)
             << " memory_locked=" << (status.memory_locked ? 1 : 0)
             << " led=" << (status.led_on ? 1 : 0);
    return response.str();
}

std::string IpcServer::handle_command(const std::string& command)
{
    if (command == "PING" || command == "STATUS") {
        return status_response();
    }
    if (command == "START") {
        commands_.last_heartbeat_ns.store(monotonic_time_ns());
        commands_.enable_requested.store(true);
        return "OK start_requested";
    }
    if (command == "HEARTBEAT") {
        commands_.last_heartbeat_ns.store(monotonic_time_ns());
        return "OK heartbeat";
    }
    if (command == "STOP") {
        commands_.enable_requested.store(false);
        return "OK stop_requested";
    }
    if (command == "SHUTDOWN") {
        commands_.enable_requested.store(false);
        commands_.shutdown_requested.store(true);
        return "OK shutdown_requested";
    }
    return "ERR expected PING, STATUS, START, HEARTBEAT, STOP, or SHUTDOWN";
}

bool IpcServer::run()
{
    if (!open_socket()) {
        commands_.shutdown_requested.store(true);
        return false;
    }

    while (!commands_.shutdown_requested.load()) {
        pollfd event{descriptor_, POLLIN, 0};
        const int poll_result = poll(&event, 1, poll_timeout_ms);
        if (poll_result < 0) {
            if (errno == EINTR) {
                continue;
            }
            std::cerr << "Socket poll failed: " << std::strerror(errno) << '\n';
            commands_.shutdown_requested.store(true);
            return false;
        }
        if (poll_result == 0 || !(event.revents & POLLIN)) {
            continue;
        }

        const int client = accept(descriptor_, nullptr, nullptr);
        if (client < 0) {
            if (errno == EINTR) {
                continue;
            }
            std::cerr << "Socket accept failed: " << std::strerror(errno)
                      << '\n';
            continue;
        }

        const timeval receive_timeout{1, 0};
        setsockopt(client, SOL_SOCKET, SO_RCVTIMEO, &receive_timeout,
                   sizeof(receive_timeout));

        const std::string command = read_command(client);
        const std::string response = command.empty()
                                         ? "ERR empty or oversized command"
                                         : handle_command(command);
        write_response(client, response);
        close(client);
    }

    close_socket();
    return true;
}

} // namespace control_loop_hello
