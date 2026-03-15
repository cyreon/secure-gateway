#pragma once

#include <cstdint>

extern "C" {
#include <IfxPort.h>
#include <IfxPort_PinMap.h>
}

namespace ifx {

// ---------------------------------------------------------------------------
// LED polarity — determines which GPIO state turns the LED on
// ---------------------------------------------------------------------------

enum class LedPolarity : bool {
    ActiveHigh = true,   // GPIO high  → LED on
    ActiveLow  = false,  // GPIO low   → LED on (common in AURIX eval boards)
};

// ---------------------------------------------------------------------------
// LedDescriptor — compile-time LED configuration
//
// All board LED descriptors are constexpr so they consume zero RAM at runtime;
// the compiler folds pin port/index lookups into immediate operands.
//
// Usage:
//   led_on(LED_0);
//   led_toggle(LED_RGB_R);
// ---------------------------------------------------------------------------

struct LedDescriptor {
    const IfxPort_Pin* pin;      // GPIO pin (non-null, points to ROM table)
    LedPolarity        polarity;
};

// AURIX TC377 TX evaluation board LED assignments
inline constexpr LedDescriptor LED_0     { &IfxPort_P33_14, LedPolarity::ActiveLow };
inline constexpr LedDescriptor LED_1     { &IfxPort_P34_4,  LedPolarity::ActiveLow };
inline constexpr LedDescriptor LED_RGB_R { &IfxPort_P34_5,  LedPolarity::ActiveLow };
inline constexpr LedDescriptor LED_RGB_G { &IfxPort_P33_15, LedPolarity::ActiveLow };
inline constexpr LedDescriptor LED_RGB_B { &IfxPort_P34_3,  LedPolarity::ActiveLow };

// ---------------------------------------------------------------------------
// LED operations — inline so the compiler can fold the polarity logic when
// the LedDescriptor argument is a constexpr constant
// ---------------------------------------------------------------------------

inline void led_init(const LedDescriptor& d) noexcept {
    // Drive the pin to the "off" state before enabling output
    if (d.polarity == LedPolarity::ActiveLow) {
        IfxPort_setPinHigh(d.pin->port, d.pin->pinIndex);
    } else {
        IfxPort_setPinLow(d.pin->port, d.pin->pinIndex);
    }
    IfxPort_setPinMode(d.pin->port, d.pin->pinIndex,
                       IfxPort_Mode_outputPushPullGeneral);
}

inline void led_on(const LedDescriptor& d) noexcept {
    if (d.polarity == LedPolarity::ActiveLow) {
        IfxPort_setPinLow(d.pin->port, d.pin->pinIndex);
    } else {
        IfxPort_setPinHigh(d.pin->port, d.pin->pinIndex);
    }
}

inline void led_off(const LedDescriptor& d) noexcept {
    if (d.polarity == LedPolarity::ActiveLow) {
        IfxPort_setPinHigh(d.pin->port, d.pin->pinIndex);
    } else {
        IfxPort_setPinLow(d.pin->port, d.pin->pinIndex);
    }
}

inline void led_toggle(const LedDescriptor& d) noexcept {
    IfxPort_togglePin(d.pin->port, d.pin->pinIndex);
}

} // namespace ifx
