#include <robotcontrol.h>

#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>

namespace {

constexpr const char* default_socket_path =
    "/tmp/pid-inverted-pendulum-hello.sock";
constexpr std::size_t maximum_command_length = 128;
constexpr int maximum_blink_count = 10;
constexpr auto blink_interval = std::chrono::milliseconds{250};

volatile std::sig_atomic_t stop_requested = 0;

void request_stop(int)
{
    stop_requested = 1;
}

class Led final {
public:
    explicit Led(const bool dry_run) : dry_run_(dry_run) {}

    ~Led()
    {
        off();
    }

    bool set(const bool on) const
    {
        return dry_run_ || rc_led_set(RC_LED_GREEN, on ? 1 : 0) == 0;
    }

    void off() const
    {
        if (!dry_run_) {
            rc_led_set(RC_LED_GREEN, 0);
        }
    }

private:
    bool dry_run_;
};

class UnixServer final {
public:
    explicit UnixServer(std::string socket_path)
        : socket_path_(std::move(socket_path))
    {
        sockaddr_un address {};
        if (socket_path_.size() >= sizeof(address.sun_path)) {
            throw std::runtime_error("Socket path is too long");
        }

        struct stat existing_path {};
        if (lstat(socket_path_.c_str(), &existing_path) == 0) {
            if (!S_ISSOCK(existing_path.st_mode)) {
                throw std::runtime_error("Refusing to replace a non-socket path");
            }
            if (unlink(socket_path_.c_str()) != 0) {
                throw_system_error("Failed to remove stale socket");
            }
        } else if (errno != ENOENT) {
            throw_system_error("Failed to inspect socket path");
        }

        descriptor_ = socket(AF_UNIX, SOCK_STREAM, 0);
        if (descriptor_ < 0) {
            throw_system_error("Failed to create socket");
        }

        address.sun_family = AF_UNIX;
        std::strncpy(address.sun_path, socket_path_.c_str(),
                     sizeof(address.sun_path) - 1);

        if (bind(descriptor_, reinterpret_cast<sockaddr*>(&address),
                 sizeof(address)) != 0) {
            throw_system_error("Failed to bind socket");
        }
        owns_path_ = true;

        if (listen(descriptor_, 4) != 0) {
            throw_system_error("Failed to listen on socket");
        }
    }

    ~UnixServer()
    {
        if (descriptor_ >= 0) {
            close(descriptor_);
        }
        if (owns_path_) {
            unlink(socket_path_.c_str());
        }
    }

    UnixServer(const UnixServer&) = delete;
    UnixServer& operator=(const UnixServer&) = delete;

    int accept_client() const
    {
        return accept(descriptor_, nullptr, nullptr);
    }

private:
    [[noreturn]] static void throw_system_error(const char* message)
    {
        throw std::runtime_error(std::string{message} + ": " +
                                 std::strerror(errno));
    }

    std::string socket_path_;
    int descriptor_ = -1;
    bool owns_path_ = false;
};

struct Options {
    std::string socket_path = default_socket_path;
    bool dry_run = false;
};

Options parse_options(const int argc, char* argv[])
{
    Options options;

    for (int index = 1; index < argc; ++index) {
        const std::string argument = argv[index];
        if (argument == "--dry-run") {
            options.dry_run = true;
        } else if (argument == "--socket" && index + 1 < argc) {
            options.socket_path = argv[++index];
        } else {
            throw std::runtime_error("Usage: hello_led_service [--dry-run] "
                                     "[--socket PATH]");
        }
    }

    return options;
}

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

    if (command.size() == maximum_command_length) {
        return {};
    }
    return command;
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

std::string handle_command(const std::string& command, const Led& led)
{
    if (command == "PING") {
        return "OK hello-led-service 1";
    }
    if (command == "SHUTDOWN") {
        stop_requested = 1;
        return "OK shutdown";
    }

    std::istringstream stream{command};
    std::string operation;
    int count = 0;
    std::string trailing;
    stream >> operation >> count;

    if (operation != "BLINK" || count < 1 || count > maximum_blink_count ||
        (stream >> trailing)) {
        return "ERR expected PING, BLINK 1..10, or SHUTDOWN";
    }

    for (int blink = 0; blink < count; ++blink) {
        if (!led.set(true)) {
            led.off();
            return "ERR failed to enable LED";
        }
        std::this_thread::sleep_for(blink_interval);

        if (!led.set(false)) {
            led.off();
            return "ERR failed to disable LED";
        }
        std::this_thread::sleep_for(blink_interval);
    }

    return "OK blink " + std::to_string(count);
}

void install_signal_handlers()
{
    struct sigaction action {};
    action.sa_handler = request_stop;
    sigemptyset(&action.sa_mask);
    action.sa_flags = 0;
    sigaction(SIGINT, &action, nullptr);
    sigaction(SIGTERM, &action, nullptr);
    std::signal(SIGPIPE, SIG_IGN);
}

} // namespace

int main(int argc, char* argv[])
{
    try {
        const Options options = parse_options(argc, argv);
        install_signal_handlers();

        const Led led{options.dry_run};
        const UnixServer server{options.socket_path};
        std::cout << "READY " << options.socket_path
                  << (options.dry_run ? " dry-run" : " hardware") << '\n'
                  << std::flush;

        while (!stop_requested) {
            const int client = server.accept_client();
            if (client < 0) {
                if (errno == EINTR) {
                    continue;
                }
                throw std::runtime_error(std::string{"accept failed: "} +
                                         std::strerror(errno));
            }

            const std::string command = read_command(client);
            const std::string response = command.empty()
                                             ? "ERR empty or oversized command"
                                             : handle_command(command, led);
            write_response(client, response);
            close(client);
        }

        led.off();
        std::cout << "STOPPED\n";
        return EXIT_SUCCESS;
    } catch (const std::exception& error) {
        std::cerr << "hello_led_service: " << error.what() << '\n';
        return EXIT_FAILURE;
    }
}
