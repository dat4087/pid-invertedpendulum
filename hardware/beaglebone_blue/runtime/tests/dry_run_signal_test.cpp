// Process-level verification that SIGTERM interrupts the absolute wait and
// reaches the dry-run daemon's safe cleanup path.

#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#include <cassert>
#include <csignal>
#include <cstdint>
#include <string>

namespace {

// Wait for the lock file because it is created only after the child installs
// signal handlers. This removes the race where SIGTERM could take its default
// action between fork/exec and handler installation.
bool wait_for_lock_file(const std::string& path)
{
    for (std::uint32_t attempt = 0; attempt < 1'000; ++attempt) {
        struct stat metadata {};
        if (stat(path.c_str(), &metadata) == 0 && S_ISREG(metadata.st_mode)) {
            return true;
        }
        usleep(1'000);
    }
    return false;
}

} // namespace

// Launch the supplied daemon binary, terminate it only after ownership is
// established, and require normal exit after its explicit shutdown apply.
int main(int argc, char* argv[])
{
    assert(argc == 2);
    const std::string lock_path =
        "/tmp/pidpendulum-signal-test-" + std::to_string(getpid());
    const std::string socket_path = lock_path + ".sock";
    unlink(lock_path.c_str());
    unlink(socket_path.c_str());

    const pid_t child = fork();
    assert(child >= 0);
    if (child == 0) {
        execl(argv[1], argv[1], "--ticks", "100000", "--lock",
              lock_path.c_str(), "--socket", socket_path.c_str(),
              static_cast<char*>(nullptr));
        _exit(127);
    }

    assert(wait_for_lock_file(lock_path));
    assert(kill(child, SIGTERM) == 0);
    int status = 0;
    assert(waitpid(child, &status, 0) == child);
    assert(WIFEXITED(status));
    assert(WEXITSTATUS(status) == 0);
    assert(unlink(lock_path.c_str()) == 0);
    assert(access(socket_path.c_str(), F_OK) != 0);
    return 0;
}
