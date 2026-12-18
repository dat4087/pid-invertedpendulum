#pragma once

// POSIX adapters used by the BeagleBone native daemon at process boundaries.
// Construction, file opening, and lock-file writes occur before arming; only
// the bounded clock operations are eligible for the periodic runtime path.

#include <pidpendulum/scheduling.hpp>

#include <string>

namespace pidpendulum {

/// CLOCK_MONOTONIC implementation of the injectable scheduling clock.
class PosixMonotonicClock final : public MonotonicClock {
public:
    /// Read CLOCK_MONOTONIC in nanoseconds, returning -1 on syscall failure.
    std::int64_t now_ns() noexcept override;

    /// Sleep against an absolute CLOCK_MONOTONIC deadline without drift.
    ClockWaitStatus sleep_until_ns(std::int64_t deadline_ns) noexcept override;
};

/// Nonblocking advisory file lock granting one daemon backend ownership.
class ProcessOwnerLock {
public:
    /// Construct without acquiring; startup code explicitly selects the path.
    ProcessOwnerLock() noexcept = default;

    /// Release the descriptor and advisory lock during every exit path.
    ~ProcessOwnerLock();

    /// Ownership is unique; copying could release or duplicate the wrong lock.
    ProcessOwnerLock(const ProcessOwnerLock&) = delete;
    /// Lock ownership cannot be reassigned between live process objects.
    ProcessOwnerLock& operator=(const ProcessOwnerLock&) = delete;

    // Acquire an existing or newly created regular lock file without following
    // symlinks. Returns immediately when another process/descriptor owns it.
    bool acquire(const std::string& path) noexcept;

    /// Close the descriptor; the persistent lock file is deliberately retained.
    void release() noexcept;

    /// Report whether this instance currently owns the advisory lock.
    bool owns_lock() const noexcept { return descriptor_ >= 0; }

    /// Return errno from the last failed acquisition, or zero after success.
    int last_error() const noexcept { return last_error_; }

private:
    int descriptor_ = -1;
    int last_error_ = 0;
};

} // namespace pidpendulum
