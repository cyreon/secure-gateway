#pragma once

#include <cstdint>

extern "C" {
#include <IfxCpu.h>
#include <IfxCpu_Irq.h>
#include <IfxScuWdt.h>
}

namespace ifx::cpu {

// ---------------------------------------------------------------------------
// Interrupt control — thin wrappers with C++ naming
// ---------------------------------------------------------------------------

inline void enable_interrupts() noexcept {
    IfxCpu_enableInterrupts();
}

[[nodiscard]] inline bool disable_interrupts() noexcept {
    return static_cast<bool>(IfxCpu_disableInterrupts());
}

inline void restore_interrupts(bool was_enabled) noexcept {
    IfxCpu_restoreInterrupts(static_cast<boolean>(was_enabled));
}

// ---------------------------------------------------------------------------
// Watchdog control — must be called early in each core's startup
// ---------------------------------------------------------------------------

inline void disable_cpu_watchdog() noexcept {
    IfxScuWdt_disableCpuWatchdog(IfxScuWdt_getCpuWatchdogPassword());
}

inline void disable_safety_watchdog() noexcept {
    IfxScuWdt_disableSafetyWatchdog(IfxScuWdt_getSafetyWatchdogPassword());
}

// ---------------------------------------------------------------------------
// Multi-core synchronisation — wraps IfxCpu_syncEvent primitives
//
// Usage (all cores must call both in the same order):
//   cpu::emit_sync(g_sync);
//   cpu::wait_sync(g_sync, 3);   // wait for all 3 cores
// ---------------------------------------------------------------------------

inline void emit_sync(IfxCpu_syncEvent& ev) noexcept {
    IfxCpu_emitEvent(&ev);
}

inline void wait_sync(IfxCpu_syncEvent& ev, std::uint8_t cpu_count) noexcept {
    IfxCpu_waitEvent(&ev, cpu_count);
}

// ---------------------------------------------------------------------------
// ISR installation — wraps IfxCpu_Irq_installInterruptHandler
//
// handler must be an extern "C" function (no C++ name mangling).
// priority is passed as raw uint32_t because the iLLD API expects Ifx_Priority
// which is simply uint32_t underneath.
// ---------------------------------------------------------------------------

inline void install_isr(void (*handler)(), std::uint32_t priority) noexcept {
    IfxCpu_Irq_installInterruptHandler(
        reinterpret_cast<void*>(handler), priority);
}

} // namespace ifx::cpu
