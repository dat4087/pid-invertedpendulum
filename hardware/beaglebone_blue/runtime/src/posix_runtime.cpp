#include <pidpendulum/posix_runtime.hpp>

// Keep syscall-specific details out of the portable native controller core.

#include <sys/file.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <fcntl.h>
#include <limits>

namespace pidpendulum {
namespace {

constexpr std::int64_t nanoseconds_per_second = 1'000'000'000LL;

// Convert checked nonnegative nanoseconds to the ABI used by absolute sleeps.
bool to_timespec(const std::int64_t nanoseconds, timespec& result) noexcept
{
    if (nanoseconds < 0) {
        return false;
    }
    const auto seconds = nanoseconds / nanoseconds_per_second;
    if (seconds > static_cast<std::int64_t>(
                      std::numeric_limits<time_t>::max())) {
        return false;
    }
    result.tv_sec = static_cast<time_t>(seconds);
    result.tv_nsec = static_cast<long>(nanoseconds % nanoseconds_per_second);
    return true;
}

} // namespace

std::int64_t PosixMonotonicClock::now_ns() noexcept
{
    timespec now {};
    if (clock_gettime(CLOCK_MONOTONIC, &now) != 0) {
        return -1;
    }
    if (now.tv_sec > std::numeric_limits<std::int64_t>::max() /
                         nanoseconds_per_second) {
        return -1;
    }
    return static_cast<std::int64_t>(now.tv_sec) * nanoseconds_per_second +
           static_cast<std::int64_t>(now.tv_nsec);
}

ClockWaitStatus
PosixMonotonicClock::sleep_until_ns(const std::int64_t deadline_ns) noexcept
{
#if defined(__APPLE__)
    // macOS lacks clock_nanosleep/TIMER_ABSTIME. Compute the remaining interval
    // from CLOCK_MONOTONIC; the scheduler still advances absolute deadlines, so
    // oversleep never accumulates into its phase. EINTR remains observable.
    const std::int64_t now = now_ns();
    if (now < 0) {
        return ClockWaitStatus::error;
    }
    if (deadline_ns <= now) {
        return ClockWaitStatus::released;
    }
    timespec remaining {};
    if (!to_timespec(deadline_ns - now, remaining)) {
        return ClockWaitStatus::error;
    }
    if (nanosleep(&remaining, nullptr) == 0) {
        return ClockWaitStatus::released;
    }
    return errno == EINTR ? ClockWaitStatus::interrupted
                          : ClockWaitStatus::error;
#else
    timespec deadline {};
    if (!to_timespec(deadline_ns, deadline)) {
        return ClockWaitStatus::error;
    }
    const int result =
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &deadline, nullptr);
    if (result == 0) {
        return ClockWaitStatus::released;
    }
    return result == EINTR ? ClockWaitStatus::interrupted
                           : ClockWaitStatus::error;
#endif
}

ProcessOwnerLock::~ProcessOwnerLock()
{
    release();
}

bool ProcessOwnerLock::acquire(const std::string& path) noexcept
{
    release();
    last_error_ = 0;
    if (path.empty()) {
        last_error_ = EINVAL;
        return false;
    }
    const int descriptor =
        open(path.c_str(), O_RDWR | O_CREAT | O_CLOEXEC | O_NOFOLLOW, 0640);
    if (descriptor < 0) {
        last_error_ = errno;
        return false;
    }
    struct stat metadata {};
    if (fstat(descriptor, &metadata) != 0) {
        last_error_ = errno;
        close(descriptor);
        return false;
    }
    if (!S_ISREG(metadata.st_mode)) {
        last_error_ = EINVAL;
        close(descriptor);
        return false;
    }
    if (flock(descriptor, LOCK_EX | LOCK_NB) != 0) {
        last_error_ = errno;
        close(descriptor);
        return false;
    }

    // The PID is diagnostic only; flock, not file contents, establishes
    // ownership. Failure to publish diagnostics fails acquisition conservatively.
    char owner[32] {};
    const int length = std::snprintf(
        owner, sizeof(owner), "%ld\n", static_cast<long>(getpid()));
    if (length <= 0 || static_cast<std::size_t>(length) >= sizeof(owner) ||
        ftruncate(descriptor, 0) != 0 || lseek(descriptor, 0, SEEK_SET) < 0 ||
        write(descriptor, owner, static_cast<std::size_t>(length)) != length) {
        last_error_ = errno == 0 ? EIO : errno;
        close(descriptor);
        return false;
    }
    descriptor_ = descriptor;
    return true;
}

void ProcessOwnerLock::release() noexcept
{
    if (descriptor_ >= 0) {
        close(descriptor_);
        descriptor_ = -1;
    }
}

} // namespace pidpendulum
