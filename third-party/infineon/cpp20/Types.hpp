#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <type_traits>

namespace ifx {

// ---------------------------------------------------------------------------
// Strong scalar types — prevent accidental mixing of CAN IDs with priorities,
// baud rates, pin indices, etc.
//
// Declared as enum class so the underlying integer is never implicitly
// convertible.  Use ifx::to_underlying(x) to extract the raw value.
// ---------------------------------------------------------------------------

enum class CanId       : std::uint32_t {};
enum class IsrPriority : std::uint32_t {};
enum class BaudRate    : std::uint32_t {};

// CAN ID flag bits as constexpr values of the strong type
inline constexpr CanId CAN_EFF_FLAG{ 0x80000000U }; // Extended Frame Format
inline constexpr CanId CAN_RTR_FLAG{ 0x40000000U }; // Remote Transmission Request
inline constexpr CanId CAN_ERR_FLAG{ 0x20000000U }; // Error frame
inline constexpr CanId CAN_SFF_MASK{ 0x000007FFU }; // Standard 11-bit mask
inline constexpr CanId CAN_EFF_MASK{ 0x1FFFFFFFU }; // Extended 29-bit mask

inline constexpr std::uint8_t CAN_MAX_DLC  = 8;
inline constexpr std::uint8_t CAN_MAX_DLEN = 8;

// Extract the underlying integer from any strong enum
template<typename E>
    requires std::is_enum_v<E>
[[nodiscard]] constexpr auto to_underlying(E e) noexcept {
    return static_cast<std::underlying_type_t<E>>(e);
}

// Bitwise helpers for CanId flags
[[nodiscard]] constexpr CanId operator|(CanId a, CanId b) noexcept {
    return CanId{ to_underlying(a) | to_underlying(b) };
}
[[nodiscard]] constexpr CanId operator&(CanId a, CanId b) noexcept {
    return CanId{ to_underlying(a) & to_underlying(b) };
}
[[nodiscard]] constexpr bool operator==(CanId a, CanId b) noexcept {
    return to_underlying(a) == to_underlying(b);
}
[[nodiscard]] constexpr bool operator!=(CanId a, CanId b) noexcept {
    return !(a == b);
}

// ---------------------------------------------------------------------------
// CAN frame — Classical CAN 2.0B (8 bytes payload max)
//
// Layout-compatible with the Linux socket-CAN can_frame struct so firmware
// frame buffers can be compared against host-side tooling output.
// ---------------------------------------------------------------------------

struct CanFrame {
    CanId       can_id;  // 32-bit ID + EFF/RTR/ERR flag bits
    union {
        std::uint8_t len;     // payload length in bytes (0..8)
        std::uint8_t can_dlc; // deprecated alias kept for layout compat
    } __attribute__((packed));
    std::uint8_t __pad;
    std::uint8_t __res0;
    std::uint8_t len8_dlc;  // optional DLC > 8 when payload == 8 bytes
    std::uint8_t data[CAN_MAX_DLEN] __attribute__((aligned(8)));

    // Convenience view over the live payload bytes — no copy, no heap
    [[nodiscard]] constexpr std::span<const std::uint8_t> payload() const noexcept {
        return { data, static_cast<std::size_t>(len) };
    }
    [[nodiscard]] constexpr std::span<std::uint8_t> payload() noexcept {
        return { data, static_cast<std::size_t>(len) };
    }

    [[nodiscard]] constexpr bool is_extended() const noexcept {
        return (can_id & CAN_EFF_FLAG) != CanId{0};
    }
    [[nodiscard]] constexpr bool is_rtr() const noexcept {
        return (can_id & CAN_RTR_FLAG) != CanId{0};
    }
    [[nodiscard]] constexpr bool is_error() const noexcept {
        return (can_id & CAN_ERR_FLAG) != CanId{0};
    }
};
static_assert(std::is_trivially_copyable_v<CanFrame>,
              "CanFrame must be trivially copyable for ISR-safe copies");

// ---------------------------------------------------------------------------
// CAN FD frame — ISO 11898-7, up to 64 bytes payload
// ---------------------------------------------------------------------------

inline constexpr std::uint8_t CANFD_MAX_DLC  = 15;
inline constexpr std::uint8_t CANFD_MAX_DLEN = 64;

inline constexpr std::uint8_t CANFD_BRS = 0x01; // bit-rate switch
inline constexpr std::uint8_t CANFD_ESI = 0x02; // error state indicator
inline constexpr std::uint8_t CANFD_FDF = 0x04; // FD frame marker

struct CanFdFrame {
    CanId       can_id;
    std::uint8_t len;
    std::uint8_t flags;
    std::uint8_t __res0;
    std::uint8_t __res1;
    std::uint8_t data[CANFD_MAX_DLEN] __attribute__((aligned(8)));

    [[nodiscard]] constexpr std::span<const std::uint8_t> payload() const noexcept {
        return { data, static_cast<std::size_t>(len) };
    }
};
static_assert(std::is_trivially_copyable_v<CanFdFrame>);

// ---------------------------------------------------------------------------
// StaticRingBuffer<T, N> — fixed-capacity lock-free-friendly ring buffer
//
// Single-producer / single-consumer safe when T is trivially copyable and
// indices are read/written atomically (caller's responsibility).
// Does NOT use heap. Does NOT use exceptions.
// ---------------------------------------------------------------------------

template<typename T, std::size_t N>
    requires (N > 0) && std::is_trivially_copyable_v<T>
class StaticRingBuffer {
    std::array<T, N> buf_{};
    std::size_t      head_{0}; // write index
    std::size_t      tail_{0}; // read  index
    std::size_t      count_{0};

public:
    [[nodiscard]] constexpr bool empty() const noexcept { return count_ == 0; }
    [[nodiscard]] constexpr bool full()  const noexcept { return count_ == N; }
    [[nodiscard]] constexpr std::size_t size()     const noexcept { return count_; }
    [[nodiscard]] constexpr std::size_t capacity() const noexcept { return N; }

    // Returns false when full (no overwrite — caller decides policy)
    constexpr bool push(const T& item) noexcept {
        if (full()) { return false; }
        buf_[head_] = item;
        head_ = (head_ + 1) % N;
        ++count_;
        return true;
    }

    // Returns false when empty
    constexpr bool pop(T& out) noexcept {
        if (empty()) { return false; }
        out = buf_[tail_];
        tail_ = (tail_ + 1) % N;
        --count_;
        return true;
    }

    constexpr void clear() noexcept {
        head_ = tail_ = count_ = 0;
    }
};

} // namespace ifx
