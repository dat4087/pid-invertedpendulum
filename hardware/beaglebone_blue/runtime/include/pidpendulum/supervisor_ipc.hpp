#pragma once

// Local Unix-socket adapter for the Python supervisor. Parsing, peer checks,
// strings, and blocking socket syscalls remain on a non-real-time thread.

#include <pidpendulum/posix_runtime.hpp>
#include <pidpendulum/process_runtime.hpp>
#include <pidpendulum/supervision.hpp>

#include <atomic>
#include <string>

namespace pidpendulum {

/// Version-1 bounded supervisor command and telemetry server.
class SupervisorIpcServer {
public:
    // Collaborators outlive run(). shutdown_requested is set by the control
    // thread after consuming SHUTDOWN or by process composition on fatal error.
    SupervisorIpcServer(SupervisorCommandMailbox& commands,
                        SupervisorTelemetryExchange& telemetry,
                        MonotonicClock& clock,
                        SystemdNotifier& notifier,
                        std::atomic<bool>& shutdown_requested,
                        std::string socket_path);

    /// Close the descriptor and remove only the socket path this instance owns.
    ~SupervisorIpcServer();

    /// Socket ownership cannot be copied between server objects.
    SupervisorIpcServer(const SupervisorIpcServer&) = delete;
    /// Live server resources cannot be replaced through assignment.
    SupervisorIpcServer& operator=(const SupervisorIpcServer&) = delete;

    // Serve one-command connections until shutdown. Returns false on socket
    // setup or polling failure; malformed clients receive bounded ERR replies.
    bool run();

    /// Report that bind, permissions, and listen completed successfully.
    bool ready() const noexcept { return ready_.load(); }

private:
    /// Bind a same-user, mode-0660 Unix socket without replacing regular files.
    bool open_socket();

    /// Close process resources idempotently on normal and exceptional exits.
    void close_socket() noexcept;

    /// Parse one complete line and return one complete response without newline.
    std::string handle_command(const std::string& command);

    /// Format the latest coherent control-thread telemetry snapshot.
    std::string status_response();

    SupervisorCommandMailbox& commands_;
    SupervisorTelemetryExchange& telemetry_;
    MonotonicClock& clock_;
    SystemdNotifier& notifier_;
    std::atomic<bool>& shutdown_requested_;
    std::string socket_path_;
    int descriptor_ = -1;
    bool owns_path_ = false;
    std::atomic<bool> ready_ {false};
};

} // namespace pidpendulum
