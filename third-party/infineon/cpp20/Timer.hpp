#pragma once

#include "Atomic.hpp"
#include "Cpu.hpp"

#include <cstdint>

extern "C" {
#include <IfxStm.h>
#include <IfxCpu_Irq.h>
#include <SysSe/Bsp/Bsp.h>
}

namespace ifx {

// ---------------------------------------------------------------------------
// SysTimer — millisecond-resolution monotonic timer driven by STM0
//
// Architecture:
//   - One STM0 compare interrupt fires every 1 ms (configured in init())
//   - The ISR calls SysTimer::instance().on_tick() to increment ms_count_
//   - ms_count_ is std::atomic<uint32_t> → safe to read from task and ISR
//
// Usage:
//   SysTimer::instance().init(IsrPriority{ISR_PRIORITY_STM0_TICK});
//   uint32_t t = SysTimer::instance().now_ms();
//
// ISR wiring (in a .cpp file):
//   IFX_ISR_BEGIN
//   IFX_INTERRUPT(timer_isr_tick_handler, 0, ISR_PRIORITY_STM0_TICK) {
//       SysTimer::instance().on_tick();
//   }
//   IFX_ISR_END
// ---------------------------------------------------------------------------

class SysTimer {
    IsrAtomic<std::uint32_t> ms_count_{0};
    std::uint32_t            ticks_per_ms_{0};

    // Singleton — static storage, no heap
    SysTimer() noexcept = default;

public:
    SysTimer(const SysTimer&)            = delete;
    SysTimer& operator=(const SysTimer&) = delete;
    SysTimer(SysTimer&&)                 = delete;
    SysTimer& operator=(SysTimer&&)      = delete;

    [[nodiscard]] static SysTimer& instance() noexcept {
        static SysTimer inst;
        return inst;
    }

    // Call once from core0_main(), before enabling interrupts
    void init(IsrPriority tick_prio) noexcept {
        IfxStm_CompareConfig cfg;
        ms_count_.store(0, std::memory_order_relaxed);
        ticks_per_ms_ = IfxStm_getTicksFromMilliseconds(&MODULE_STM0, 1);
        IfxStm_enableOcdsSuspend(&MODULE_STM0);
        IfxStm_initCompareConfig(&cfg);
        cfg.comparator          = IfxStm_Comparator_0;
        cfg.comparatorInterrupt = IfxStm_ComparatorInterrupt_ir0;
        cfg.compareOffset       = IfxStm_ComparatorOffset_0;
        cfg.compareSize         = IfxStm_ComparatorSize_32Bits;
        cfg.triggerPriority     = to_underlying(tick_prio);
        cfg.typeOfService       = IfxSrc_Tos_cpu0;
        cfg.ticks               = ticks_per_ms_;
        IfxStm_initCompare(&MODULE_STM0, &cfg);
    }

    // Read current time — safe from any context
    [[nodiscard]] std::uint32_t now_ms() const noexcept {
        return ms_count_.load(std::memory_order_relaxed);
    }

    // Called from the STM0 ISR every 1 ms — must be fast and non-blocking
    void on_tick() noexcept {
        relaxed_inc(ms_count_);

        IfxStm_increaseCompare(&MODULE_STM0, IfxStm_Comparator_0, ticks_per_ms_);

        // Guard against wrap-around: if the new compare is already in the past,
        // reset to (now + ticks_per_ms) to avoid missing ticks
        const std::uint32_t now     = IfxStm_getLower(&MODULE_STM0);
        const std::uint32_t compare = IfxStm_getCompare(&MODULE_STM0, IfxStm_Comparator_0);
        if ((compare - now) > ticks_per_ms_) {
            IfxStm_updateCompare(&MODULE_STM0, IfxStm_Comparator_0,
                                 now + ticks_per_ms_);
        }

        IfxStm_clearCompareFlag(&MODULE_STM0, IfxStm_Comparator_0);
    }
};

} // namespace ifx
