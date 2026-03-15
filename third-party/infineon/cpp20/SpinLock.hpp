#pragma once

#include <cstdint>

extern "C" {
#include <IfxCpu.h>
}

namespace ifx {

// ---------------------------------------------------------------------------
// SpinLock — wraps IfxCpu_spinLock with C++ ownership semantics
//
// The TriCore spinlock primitive (IfxCpu_setSpinLock / IfxCpu_resetSpinLock)
// is combined with interrupt enable/disable so that a lock held in task
// context also blocks the ISR from preempting the critical section.
//
// Non-copyable, non-movable: intended as a member of a hardware driver class.
// ---------------------------------------------------------------------------

class SpinLock {
    IfxCpu_spinLock raw_{};

public:
    SpinLock() noexcept = default;

    SpinLock(const SpinLock&)            = delete;
    SpinLock& operator=(const SpinLock&) = delete;
    SpinLock(SpinLock&&)                 = delete;
    SpinLock& operator=(SpinLock&&)      = delete;

    // Low-level acquire: disables interrupts, spins until the lock is free.
    // Returns the previous interrupt-enable state (pass to release()).
    [[nodiscard]] bool acquire() noexcept {
        // IfxCpu_disableInterrupts() returns boolean (unsigned char) — safe
        // to narrow to bool: non-zero means interrupts were enabled.
        bool ie = static_cast<bool>(IfxCpu_disableInterrupts());
        IfxCpu_setSpinLock(&raw_, UINT32_MAX);
        return ie;
    }

    // Low-level release: releases the lock and restores interrupt state.
    void release(bool saved_ie) noexcept {
        IfxCpu_resetSpinLock(&raw_);
        if (saved_ie) {
            IfxCpu_enableInterrupts();
        }
    }
};

// ---------------------------------------------------------------------------
// SpinLockGuard — RAII critical-section guard
//
// Acquires the lock on construction, releases on destruction (scope exit).
// Interrupt state is saved and restored automatically.
//
// Usage:
//   SpinLock lock;
//   {
//       SpinLockGuard guard{lock};
//       // critical section — interrupts disabled, lock held
//   }  // lock released, interrupts restored here
// ---------------------------------------------------------------------------

class [[nodiscard]] SpinLockGuard {
    SpinLock& lock_;
    bool      saved_ie_;

public:
    explicit SpinLockGuard(SpinLock& lock) noexcept
        : lock_{lock}, saved_ie_{lock.acquire()} {}

    ~SpinLockGuard() noexcept {
        lock_.release(saved_ie_);
    }

    SpinLockGuard(const SpinLockGuard&)            = delete;
    SpinLockGuard& operator=(const SpinLockGuard&) = delete;
    SpinLockGuard(SpinLockGuard&&)                 = delete;
    SpinLockGuard& operator=(SpinLockGuard&&)      = delete;
};

} // namespace ifx
