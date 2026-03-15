#pragma once

#include <cstdint>
#include <type_traits>

namespace ifx {

// ---------------------------------------------------------------------------
// Error codes exposed by the C++20 HAL
// ---------------------------------------------------------------------------

enum class CanError : std::uint8_t {
    Ok             = 0,
    NotSentBusy    = 1,
    BitStuffing    = 2,
    Form           = 3,
    Ack            = 4,
    BitDominant    = 5,
    BitRecessive   = 6,
    Crc            = 7,
    NoActivity     = 8,
    InvalidArg     = 9,
};

enum class SerialError : std::uint8_t {
    Ok       = 0,
    Io       = 1,
    Overflow = 2,
};

// ---------------------------------------------------------------------------
// Result<T, E> — discriminated union, no heap, no exceptions
//
// Usage:
//   Result<CanFrame, CanError> r = can.recv();
//   if (r.is_ok()) { use(r.value()); }
//   else           { handle(r.error()); }
//
// Invariant: exactly one of value_ / error_ is live at any time.
// T and E must be trivially copyable for ISR-safe use.
// ---------------------------------------------------------------------------

template<typename T, typename E>
class Result {
    static_assert(std::is_trivially_copyable_v<T>,
                  "Result<T,E>: T must be trivially copyable for ISR safety");
    static_assert(std::is_trivially_copyable_v<E>,
                  "Result<T,E>: E must be trivially copyable for ISR safety");

    union Storage {
        T value;
        E error;
        // Trivial members — union requires no special ctor/dtor
        constexpr Storage() noexcept : error{} {}
    } storage_;
    bool ok_;

    // Private constructor — use ok()/err() factories
    constexpr explicit Result(bool is_ok) noexcept : ok_{is_ok} {}

public:
    [[nodiscard]] static constexpr Result ok(const T& v) noexcept {
        Result r{true};
        r.storage_.value = v;
        return r;
    }

    [[nodiscard]] static constexpr Result err(const E& e) noexcept {
        Result r{false};
        r.storage_.error = e;
        return r;
    }

    [[nodiscard]] constexpr bool is_ok()  const noexcept { return  ok_; }
    [[nodiscard]] constexpr bool is_err() const noexcept { return !ok_; }

    // Callers must check is_ok() before calling value() / error()
    [[nodiscard]] constexpr const T& value() const noexcept { return storage_.value; }
    [[nodiscard]] constexpr const E& error() const noexcept { return storage_.error; }
    [[nodiscard]] constexpr       T& value()       noexcept { return storage_.value; }
    [[nodiscard]] constexpr       E& error()       noexcept { return storage_.error; }

    // value_or: return value if ok, otherwise fallback
    [[nodiscard]] constexpr T value_or(const T& fallback) const noexcept {
        return ok_ ? storage_.value : fallback;
    }
};

// ---------------------------------------------------------------------------
// Result<void, E> — partial specialisation for operations with no return value
// ---------------------------------------------------------------------------

template<typename E>
class Result<void, E> {
    static_assert(std::is_trivially_copyable_v<E>,
                  "Result<void,E>: E must be trivially copyable for ISR safety");
    E    error_{};
    bool ok_;

    constexpr explicit Result(bool is_ok) noexcept : ok_{is_ok} {}

public:
    [[nodiscard]] static constexpr Result ok() noexcept {
        return Result{true};
    }

    [[nodiscard]] static constexpr Result err(const E& e) noexcept {
        Result r{false};
        r.error_ = e;
        return r;
    }

    [[nodiscard]] constexpr bool is_ok()  const noexcept { return  ok_; }
    [[nodiscard]] constexpr bool is_err() const noexcept { return !ok_; }

    [[nodiscard]] constexpr const E& error() const noexcept { return error_; }
    [[nodiscard]] constexpr       E& error()       noexcept { return error_; }
};

} // namespace ifx
