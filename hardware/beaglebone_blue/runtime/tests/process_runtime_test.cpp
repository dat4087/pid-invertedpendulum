#include <pidpendulum/process_runtime.hpp>

#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <cassert>
#include <cstdlib>
#include <cstring>
#include <string>

namespace {

using namespace pidpendulum;

// The committed deployment profile must be understood identically by schema
// validation and the native startup parser, including safety-critical units.
void test_committed_runtime_profile_loads(const char* path)
{
    RuntimeProcessConfig config;
    assert(load_runtime_process_config(path, config));
    assert(config.schema_version == 1);
    assert(config.runtime_id == "blue-dry-run-v1");
    assert(config.motor_polarity == -1);
    assert(config.control_period_ns == 5'000'000);
    assert(config.lease_duration_ns == 500'000'000);
    assert(config.lease_renewal_period_ns == 100'000'000);
    assert(config.fault_bridge_mode == BridgeMode::standby);
    assert(config.maximum_pendulum_velocity_rad_s == 27.0);
    assert(config.realtime_priority == 50);
}

// The dedicated powered profile raises only the qualified pendulum-rate
// envelope while preserving the common scheduling and lease contract.
void test_effective_v2_runtime_profile_loads(const char* path)
{
    RuntimeProcessConfig config;
    assert(load_runtime_process_config(path, config));
    assert(config.runtime_id == "blue-powered-hybrid-effective-v2");
    assert(config.maximum_pendulum_velocity_rad_s == 35.0);
    assert(config.motor_polarity == -1);
    assert(config.control_period_ns == 5'000'000);
    assert(config.lease_duration_ns == 500'000'000);
}

// Required realtime mode must fail closed when supplied an invalid FIFO
// priority, while best-effort mode may report the same failure and continue.
void test_realtime_requirement_controls_failure_policy()
{
    RuntimeProcessConfig config;
    config.lock_memory = false;
    config.prefault_stack = false;
    config.realtime_priority = 0;
    config.require_realtime = true;
    RealtimeSetupStatus required_status;
    assert(!configure_realtime_process(config, required_status));
    assert(!required_status.scheduling_enabled);
    assert(required_status.scheduling_error != 0);

    config.require_realtime = false;
    RealtimeSetupStatus best_effort_status;
    assert(configure_realtime_process(config, best_effort_status));
    assert(!best_effort_status.scheduling_enabled);
}

// The dependency-free notifier must send exact systemd datagrams to the
// inherited endpoint without requiring or linking libsystemd.
void test_systemd_notifier_uses_notify_socket()
{
    const std::string path =
        "/tmp/pidpendulum-notify-test-" + std::to_string(getpid());
    unlink(path.c_str());
    const int receiver = socket(AF_UNIX, SOCK_DGRAM, 0);
    assert(receiver >= 0);
    sockaddr_un address {};
    address.sun_family = AF_UNIX;
    std::strncpy(address.sun_path, path.c_str(), sizeof(address.sun_path) - 1);
    assert(bind(receiver, reinterpret_cast<sockaddr*>(&address),
                sizeof(address)) == 0);
    assert(setenv("NOTIFY_SOCKET", path.c_str(), 1) == 0);
    SystemdNotifier notifier;
    assert(notifier.available());
    assert(notifier.notify("READY=1"));
    char message[32] {};
    const ssize_t received = recv(receiver, message, sizeof(message), 0);
    assert(received == 7);
    assert(std::string(message, static_cast<std::size_t>(received)) == "READY=1");
    unsetenv("NOTIFY_SOCKET");
    close(receiver);
    assert(unlink(path.c_str()) == 0);
}

} // namespace

// Run startup/runtime boundary tests with the committed profile path from CMake.
int main(int argc, char* argv[])
{
    assert(argc == 3);
    test_committed_runtime_profile_loads(argv[1]);
    test_effective_v2_runtime_profile_loads(argv[2]);
    test_realtime_requirement_controls_failure_policy();
    test_systemd_notifier_uses_notify_socket();
    return 0;
}
