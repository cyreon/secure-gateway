#pragma once

#include <atomic>
#include <cstdint>
#include <type_traits>

namespace ifx {

// ---------------------------------------------------------------------------
// IsrAtomic<T> — std::atomic alias with embedded-safety assertions
//
// On TriCore TC3xx, LDMST / SWAP instructions make 32-bit atomics lock-free.
// This wrapper enforces that invariant at compile-time and documents intent.
//
// Usage: IsrAtomic<uint32_t> counter{0};
//        counter.fetch_add(1, std::memory_order_relaxed);  // safe from ISR
// ---------------------------------------------------------------------------

template<typename T>
    requires std::is_integral_v<T> || std::is_enum_v<T>
using IsrAtomic = std::atomic<T>;

// Compile-time check — enforced when the first IsrAtomic<uint32_t> is used
static_assert(std::atomic<std::uint32_t>::is_always_lock_free,
              "std::atomic<uint32_t> is not lock-free on this target; "
              "ISR-safe counters would be broken");
static_assert(std::atomic<std::uint8_t>::is_always_lock_free,
              "std::atomic<uint8_t> is not lock-free on this target");

// ---------------------------------------------------------------------------
// Convenience load / store helpers with explicit relaxed ordering
//
// Use relaxed ordering for monotonic counters updated in ISRs where ordering
// w.r.t. other memory operations is not required (stats, tick counters, etc.).
// Use acquire/release ordering across synchronisation points.
// ---------------------------------------------------------------------------

template<typename T>
[[nodiscard]] inline T relaxed_load(const IsrAtomic<T>& a) noexcept {
    return a.load(std::memory_order_relaxed);
}

template<typename T>
inline void relaxed_store(IsrAtomic<T>& a, T v) noexcept {
    a.store(v, std::memory_order_relaxed);
}

template<typename T>
inline T relaxed_inc(IsrAtomic<T>& a) noexcept {
    return a.fetch_add(T{1}, std::memory_order_relaxed);
}

} // namespace ifx
