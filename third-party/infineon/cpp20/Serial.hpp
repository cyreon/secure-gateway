#pragma once

#include "Atomic.hpp"
#include "Result.hpp"
#include "Types.hpp"

#include <cstddef>
#include <cstdint>
#include <span>

extern "C" {
#include <Asclin/Asc/IfxAsclin_Asc.h>
#include <Asclin/Std/IfxAsclin.h>
#include <IfxCpu_Irq.h>
#include <SysSe/Bsp/Bsp.h>
}

namespace ifx {

// ---------------------------------------------------------------------------
// SerialConfig — compile-time UART configuration
//
// Passed to SerialDevice::init(); all fields have sensible defaults for the
// AURIX TC377 eval board ASCLIN0 channel.
// ---------------------------------------------------------------------------

struct SerialConfig {
    Ifx_ASCLIN*              module        = &MODULE_ASCLIN0;
    const IfxAsclin_Asc_Pin* tx_pin        = &IfxAsclin0_TX_P33_9_OUT;
    const IfxAsclin_Asc_Pin* rx_pin        = &IfxAsclin0_RXD_P33_10_IN;
    std::uint32_t            baudrate      = 115200;
    IsrPriority              tx_priority   = IsrPriority{1};
    IsrPriority              rx_priority   = IsrPriority{2};
    IsrPriority              err_priority  = IsrPriority{0};
    std::uint16_t            buf_size      = 64;
};

// ---------------------------------------------------------------------------
// SerialDevice — type-safe UART driver over ASCLIN
//
// Memory layout: all buffers are statically allocated inside the object
// (no heap). The instance is a process-lifetime singleton.
//
// Thread/ISR safety:
//   putc() performs direct MMIO register writes (poll-until-TC) without
//   taking any lock — this is intentional: the ASCLIN transmit-complete flag
//   is the hardware synchronisation mechanism.
//   getc() is non-blocking and returns SerialError::Ok {-1 as value} when
//   the RX FIFO is empty.
//
// ISR wiring (in the application .cpp file):
//   IFX_ISR_BEGIN
//   IFX_INTERRUPT(serial_isr_transmit_handler, 0, ISR_PRIORITY_SERIAL_WRITE) {
//       SerialDevice::instance().on_transmit();
//   }
//   IFX_INTERRUPT(serial_isr_receive_handler,  0, ISR_PRIORITY_SERIAL_READ) {
//       SerialDevice::instance().on_receive();
//   }
//   IFX_INTERRUPT(serial_isr_error_handler,    0, ISR_PRIORITY_SERIAL_ERROR) {
//       SerialDevice::instance().on_error();
//   }
//   IFX_ISR_END
// ---------------------------------------------------------------------------

class SerialDevice {
    static constexpr std::uint16_t kMaxBufSize = 256;

    IfxAsclin_Asc handle_{};

    // Static storage for iLLD FIFO objects — sized for max expected buf_size
    alignas(8) std::uint8_t tx_buf_[kMaxBufSize + sizeof(Ifx_Fifo) + 8]{};
    alignas(8) std::uint8_t rx_buf_[kMaxBufSize + sizeof(Ifx_Fifo) + 8]{};

    SerialDevice() noexcept = default;

public:
    SerialDevice(const SerialDevice&)            = delete;
    SerialDevice& operator=(const SerialDevice&) = delete;
    SerialDevice(SerialDevice&&)                 = delete;
    SerialDevice& operator=(SerialDevice&&)      = delete;

    [[nodiscard]] static SerialDevice& instance() noexcept {
        static SerialDevice inst;
        return inst;
    }

    // Initialise ASCLIN hardware and install ISR handlers.
    // Call once from core0_main() before any putc/getc.
    [[nodiscard]] Result<void, SerialError> init(const SerialConfig& cfg) noexcept {
        IfxAsclin_Asc_Config config{};
        IfxAsclin_Asc_Pins   pins{};

        IfxAsclin_Asc_initModuleConfig(&config, cfg.module);

        config.baudrate.prescaler      = 1;
        config.baudrate.baudrate       = cfg.baudrate;
        config.baudrate.oversampling   = IfxAsclin_OversamplingFactor_16;

        config.bitTiming.medianFilter       = IfxAsclin_SamplesPerBit_three;
        config.bitTiming.samplePointPosition = IfxAsclin_SamplePointPosition_8;

        config.interrupt.txPriority    = to_underlying(cfg.tx_priority);
        config.interrupt.rxPriority    = to_underlying(cfg.rx_priority);
        config.interrupt.erPriority    = to_underlying(cfg.err_priority);
        config.interrupt.typeOfService = IfxSrc_Tos_cpu0;

        config.txBuffer     = tx_buf_;
        config.txBufferSize = cfg.buf_size;
        config.rxBuffer     = rx_buf_;
        config.rxBufferSize = cfg.buf_size;

        pins.pinDriver = IfxPort_PadDriver_cmosAutomotiveSpeed1;
        pins.tx        = cfg.tx_pin;
        pins.txMode    = IfxPort_OutputMode_pushPull;
        pins.rx        = cfg.rx_pin;
        pins.rxMode    = IfxPort_InputMode_pullUp;
        config.pins    = &pins;

        IfxAsclin_Asc_initModule(&handle_, &config);

        return Result<void, SerialError>::ok();
    }

    // Install software-managed ISR handlers (must be called after init())
    void install_isrs(void (*tx_fn)(), void (*rx_fn)(), void (*err_fn)(),
                      IsrPriority tx_prio, IsrPriority rx_prio,
                      IsrPriority err_prio) noexcept {
        IfxCpu_Irq_installInterruptHandler(
            reinterpret_cast<void*>(tx_fn),  to_underlying(tx_prio));
        IfxCpu_Irq_installInterruptHandler(
            reinterpret_cast<void*>(rx_fn),  to_underlying(rx_prio));
        IfxCpu_Irq_installInterruptHandler(
            reinterpret_cast<void*>(err_fn), to_underlying(err_prio));
    }

    // Write a single byte — blocks until the ASCLIN TC (transmit-complete) flag
    // is set.  Direct MMIO access is used to bypass the iLLD FIFO for
    // deterministic latency (same approach as the original serial.c).
    [[nodiscard]] Result<void, SerialError> putc(std::uint8_t c) noexcept {
        // Clear TC flag
        auto* tc_flag = reinterpret_cast<Ifx_ASCLIN_FLAGSCLEAR*>(
            &handle_.asclin->FLAGSCLEAR);
        tc_flag->B.TCC = 1;

        // Write byte to TX data register
        volatile auto* tx_data = reinterpret_cast<volatile Ifx_ASCLIN_TXDATA*>(
            &handle_.asclin->TXDATA.U);
        tx_data->U = c;

        // Poll TC flag until transmission completes
        volatile auto* tx_flag = reinterpret_cast<volatile Ifx_ASCLIN_FLAGS*>(
            &handle_.asclin->FLAGS);
        while (tx_flag->B.TC == FALSE) { /* busy-wait */ }

        return Result<void, SerialError>::ok();
    }

    // Write a span of bytes — LF → CR LF translation (matches original write())
    [[nodiscard]] Result<std::size_t, SerialError>
    write(std::span<const std::uint8_t> data) noexcept {
        std::size_t written = 0;
        for (std::uint8_t byte : data) {
            if (byte == '\n') {
                if (putc('\r').is_err()) {
                    return Result<std::size_t, SerialError>::err(SerialError::Io);
                }
                ++written;
            }
            if (putc(byte).is_err()) {
                return Result<std::size_t, SerialError>::err(SerialError::Io);
            }
            ++written;
        }
        return Result<std::size_t, SerialError>::ok(written);
    }

    // Non-blocking read — returns -1 if RX FIFO is empty
    [[nodiscard]] Result<int, SerialError> getc() noexcept {
        if (IfxAsclin_Asc_getReadCount(&handle_) == 0) {
            return Result<int, SerialError>::ok(-1);
        }
        return Result<int, SerialError>::ok(
            static_cast<int>(IfxAsclin_Asc_blockingRead(&handle_)));
    }

    // ISR callbacks — called from extern "C" ISR functions
    void on_transmit() noexcept { IfxAsclin_Asc_isrTransmit(&handle_); }
    void on_receive()  noexcept { IfxAsclin_Asc_isrReceive(&handle_);  }
    void on_error()    noexcept { IfxAsclin_Asc_isrError(&handle_);    }

    // Raw handle access — for iLLD functions not yet wrapped
    [[nodiscard]] IfxAsclin_Asc& handle() noexcept { return handle_; }
};

} // namespace ifx
