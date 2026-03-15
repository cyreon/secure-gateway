#pragma once

// ---------------------------------------------------------------------------
// ISR linkage helpers for C++20 translation units
//
// Problem: IFX_INTERRUPT(fn, vec, prio) expands (with IFX_USE_SW_MANAGED_INT)
// to just `void fn(void)`. When this appears inside a .cpp file, the function
// has C++ linkage by default. The iLLD interrupt installer
// (IfxCpu_Irq_installInterruptHandler) takes a raw function pointer, and the
// TriCore startup assembly refers to ISR symbols by name — both require plain
// C (unmangled) linkage.
//
// Solution: wrap every IFX_INTERRUPT definition inside IFX_ISR_BEGIN /
// IFX_ISR_END so the function is emitted with extern "C" linkage.
//
// Usage in a .cpp file:
//
//   IFX_ISR_BEGIN
//   IFX_INTERRUPT(my_isr, 0, ISR_PRIORITY_FOO) {
//       // handler body — may call C++ member functions
//       MyDevice::instance().on_event();
//   }
//   IFX_ISR_END
//
// Multiple ISRs may appear between a single IFX_ISR_BEGIN / IFX_ISR_END pair.
// ---------------------------------------------------------------------------

extern "C" {
#include <Ifx_Cfg.h>                     // pulls in IFX_USE_SW_MANAGED_INT
#include <Infra/Platform/Tricore/Compilers/Compilers.h>  // IFX_INTERRUPT macro
}

// Open an extern "C" block for ISR definitions in C++ TUs
#define IFX_ISR_BEGIN  extern "C" {

// Close the extern "C" block
#define IFX_ISR_END    }
