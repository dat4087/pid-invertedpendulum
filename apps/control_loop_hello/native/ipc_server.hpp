#pragma once

// Lower-priority command and telemetry endpoint for the Python supervisor.
//
// IpcServer never drives hardware. It validates text commands, updates atomic
// intent in CommandMailbox, and serializes telemetry snapshots. It is run on a
// separate thread so a slow client cannot delay the 200 Hz control thread.

#include "control_types.hpp"

#include <string>

namespace control_loop_hello {

class IpcServer final {
public:
    IpcServer(CommandMailbox& commands, const TelemetryStore& telemetry,
              std::string socket_path);
    ~IpcServer();

    IpcServer(const IpcServer&) = delete;
    IpcServer& operator=(const IpcServer&) = delete;

    // Poll until shutdown is requested. Returns false only for server-level
    // setup or polling failures; malformed client commands receive ERR replies.
    bool run();

private:
    // Socket-path ownership is tracked so cleanup never removes a path that
    // this instance did not successfully bind.
    bool open_socket();
    void close_socket();
    std::string handle_command(const std::string& command);
    std::string status_response() const;

    CommandMailbox& commands_;
    const TelemetryStore& telemetry_;
    std::string socket_path_;
    int descriptor_ = -1;
    bool owns_path_ = false;
};

} // namespace control_loop_hello
