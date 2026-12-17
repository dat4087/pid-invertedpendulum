#pragma once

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

    bool run();

private:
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
