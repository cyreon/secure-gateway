// CanSerial.cpp — provides CanDevice::_putc via SerialDevice
//
// This file exists solely to break what would otherwise be a header-level
// mutual inclusion between Can.hpp and Serial.hpp.  Both types are fully
// defined here and the thin bridge can be inlined by the linker.

#include "Can.hpp"
#include "Serial.hpp"

namespace ifx {

void CanDevice::_putc(std::uint8_t c) noexcept {
    SerialDevice::instance().putc(c);
}

} // namespace ifx
