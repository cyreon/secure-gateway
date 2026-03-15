#pragma once

#include "Atomic.hpp"
#include "Led.hpp"
#include "Result.hpp"
#include "SpinLock.hpp"
#include "Types.hpp"

#include <cstdint>
#include <span>

extern "C" {
#include <Can/Can/IfxCan_Can.h>
#include <Can/Std/IfxCan.h>
#include <IfxCpu_Irq.h>
#include <IfxPort.h>
#include <IfxPort_PinMap.h>
#include <SysSe/Bsp/Bsp.h>
#include <IfxStm.h>
}

namespace ifx {

// ---------------------------------------------------------------------------
// CanStats — ISR-safe counters updated from interrupt context
//
// All fields are IsrAtomic so they can be read from task context without
// taking a lock.  Increments from ISR use relaxed ordering (monotonic stats,
// no synchronisation required with other stores).
// ---------------------------------------------------------------------------

struct CanStats {
    IsrAtomic<std::uint32_t> sent    {0};
    IsrAtomic<std::uint32_t> received{0};
    IsrAtomic<std::uint32_t> lost    {0};
    IsrAtomic<CanError>      last_error{CanError::Ok};
};

// ---------------------------------------------------------------------------
// CanPortConfig — compile-time CAN node pin/port configuration
// ---------------------------------------------------------------------------

struct CanPortConfig {
    Ifx_CAN*                     module;
    const IfxCan_Can_TxPin*      tx_pin;
    const IfxCan_Can_RxPin*      rx_pin;
    const IfxPort_Pin*           stb_pin;  // transceiver standby pin (active-low)
    IfxPort_PadDriver            pad_driver = IfxPort_PadDriver_cmosAutomotiveSpeed2;
    IfxPort_OutputMode           tx_mode    = IfxPort_OutputMode_pushPull;
    IfxPort_InputMode            rx_mode    = IfxPort_InputMode_pullUp;
};

// Default AURIX TC377 eval board CAN2 / node 1 (TX) + node 0 (RX) config
inline const CanPortConfig kDefaultCanPortConfig {
    .module     = &MODULE_CAN2,
    .tx_pin     = &IfxCan_TXD21_P20_3_OUT,
    .rx_pin     = &IfxCan_RXD21D_P32_2_IN,
    .stb_pin    = &IfxPort_P33_0,
};

// ---------------------------------------------------------------------------
// CanIsrConfig — ISR priorities and interrupt line assignments for one node
// ---------------------------------------------------------------------------

struct CanIsrConfig {
    IsrPriority          msg_sent_prio;
    IfxCan_InterruptLine msg_sent_line  = IfxCan_InterruptLine_3;
    IsrPriority          msg_rcvd_prio;
    IfxCan_InterruptLine msg_rcvd_line  = IfxCan_InterruptLine_2;
    IsrPriority          msg_lost_prio;
    IfxCan_InterruptLine msg_lost_line  = IfxCan_InterruptLine_1;
    IsrPriority          comm_err_prio;
    IfxCan_InterruptLine comm_err_line  = IfxCan_InterruptLine_0;
    IfxSrc_Tos           type_of_svc    = IfxSrc_Tos_cpu0;
};

// ---------------------------------------------------------------------------
// CanDevice — type-safe CAN driver over iLLD IfxCan_Can
//
// Memory: all iLLD objects are stored as inline members (no heap).
// The single global instance is a Meyers singleton.
//
// Error handling: all fallible methods return Result<T, CanError>.
// The caller must check is_ok() before using the value.
//
// Thread/ISR safety:
//   - Stats counters are IsrAtomic — readable without a lock.
//   - Serial output from ISR callbacks is guarded by serial_lock_.
//   - last_error_ is an IsrAtomic<CanError>.
//
// ISR wiring (application .cpp):
//   IFX_ISR_BEGIN
//   IFX_INTERRUPT(can_irq_msg_sent, 0, ISR_PRIORITY_CAN_MSG_SENT) {
//       CanDevice::instance().on_sent();
//   }
//   IFX_INTERRUPT(can_irq_msg_rcvd, 0, ISR_PRIORITY_CAN_MSG_RCVD) {
//       CanDevice::instance().on_received();
//   }
//   IFX_INTERRUPT(can_irq_msg_lost, 0, ISR_PRIORITY_CAN_MSG_LOST) {
//       CanDevice::instance().on_lost();
//   }
//   IFX_INTERRUPT(can_irq_comm_error, 0, ISR_PRIORITY_CAN_COMM_ERROR) {
//       CanDevice::instance().on_error();
//   }
//   IFX_ISR_END
// ---------------------------------------------------------------------------

class CanDevice {
    IfxCan_Can      base_{};
    IfxCan_Can_Node tx_{};
    IfxCan_Can_Node rx_{};
    CanStats        stats_{};
    SpinLock        serial_lock_{};   // guards UART output sequences

    CanDevice() noexcept = default;

    // -----------------------------------------------------------------------
    // Internal helpers — serial output without printf / FILE*
    // -----------------------------------------------------------------------

    static void _putc(std::uint8_t c) noexcept;   // forward to SerialDevice

    static void _str(const char* s) noexcept {
        while (*s) {
            if (*s == '\n') { _putc('\r'); }
            _putc(static_cast<std::uint8_t>(*s++));
        }
    }

    static void _hex8(std::uint8_t v) noexcept {
        static constexpr char hex[] = "0123456789ABCDEF";
        _putc(static_cast<std::uint8_t>(hex[v >> 4]));
        _putc(static_cast<std::uint8_t>(hex[v & 0xFu]));
    }

    static void _hex32(std::uint32_t v) noexcept {
        static constexpr char hex[] = "0123456789ABCDEF";
        _putc('0'); _putc('x');
        for (int i = 28; i >= 0; i -= 4) {
            _putc(static_cast<std::uint8_t>(hex[(v >> i) & 0xFu]));
        }
    }

    void _print_frame(const char* prefix, const CanFrame& f) noexcept {
        SpinLockGuard guard{serial_lock_};
        _str(prefix);
        _str(" | ");
        _hex32(to_underlying(f.can_id));
        _str(" |");
        for (std::uint8_t i = 0; i < f.len; ++i) {
            _putc(' ');
            _hex8(f.data[i]);
        }
        _putc('\r'); _putc('\n');
    }

    void _print_error(CanError err) noexcept {
        static constexpr const char* kErrorStrings[] = {
            "No errors (0): CAN device operates normally",
            "Not sent busy (1): TX buffer unavailable",
            "Bit stuffing error (2): invalid bit sequence detected",
            "Form error (3): incorrect CAN frame format detected",
            "ACK error (4): no acknowledgement received",
            "Bit error (5): expected recessive, read dominant",
            "Bit error (6): expected dominant, read recessive",
            "CRC error (7): received data failed CRC check",
            "No activity (8): CAN bus shows no activity",
            "Invalid argument (9): bad parameter passed to HAL",
        };
        const auto idx = to_underlying(err);
        if (idx == 0) { return; }
        SpinLockGuard guard{serial_lock_};
        _str("!! ");
        if (idx < std::size(kErrorStrings)) {
            _str(kErrorStrings[idx]);
        } else {
            _str("Unknown error");
        }
        _putc('\r'); _putc('\n');
    }

    // -----------------------------------------------------------------------
    // Private init helpers
    // -----------------------------------------------------------------------

    void _init_pins(const CanPortConfig& port) noexcept {
        IfxPort_setPinModeOutput(port.tx_pin->pin.port,
                                 port.tx_pin->pin.pinIndex,
                                 IfxPort_OutputMode_pushPull,
                                 IfxPort_OutputIdx_general);
        IfxPort_setPinLow(port.tx_pin->pin.port, port.tx_pin->pin.pinIndex);

        IfxPort_setPinModeInput(port.rx_pin->pin.port,
                                port.rx_pin->pin.pinIndex,
                                IfxPort_InputMode_pullUp);

        IfxPort_setPinModeOutput(port.stb_pin->port,
                                 port.stb_pin->pinIndex,
                                 IfxPort_OutputMode_pushPull,
                                 IfxPort_OutputIdx_general);
        IfxPort_setPinLow(port.stb_pin->port, port.stb_pin->pinIndex);
    }

    [[nodiscard]] Result<void, CanError>
    _init_module(const CanPortConfig& port) noexcept {
        IfxCan_Can_Config cfg;
        IfxCan_Can_initModuleConfig(&cfg, port.module);
        IfxCan_Can_initModule(&base_, &cfg);
        return Result<void, CanError>::ok();
    }

    [[nodiscard]] Result<void, CanError>
    _init_tx(const CanPortConfig& port,
             const CanIsrConfig&  isr,
             bool                 loopback) noexcept {
        IfxCan_Can_NodeConfig cfg;
        IfxCan_Can_initNodeConfig(&cfg, &base_);

        if (loopback) { cfg.busLoopbackEnabled = TRUE; }
        cfg.nodeId          = IfxCan_NodeId_1;
        cfg.frame.type      = IfxCan_FrameType_transmit;

        IfxCan_Can_Pins pins{
            .padDriver  = port.pad_driver,
            .txPin      = port.tx_pin,
            .txPinMode  = port.tx_mode,
            .rxPin      = port.rx_pin,
            .rxPinMode  = port.rx_mode,
        };
        cfg.pins = &pins;

        cfg.txConfig.txMode                  = IfxCan_TxMode_queue;
        cfg.txConfig.txBufferDataFieldSize   = IfxCan_DataFieldSize_8;
        cfg.txConfig.txFifoQueueSize         = 32;
        cfg.txConfig.txEventFifoSize         = 0;
        cfg.txConfig.dedicatedTxBuffersNumber = 0;

        cfg.interruptConfig.transmissionCompletedEnabled = TRUE;
        cfg.interruptConfig.traco.priority      = to_underlying(isr.msg_sent_prio);
        cfg.interruptConfig.traco.interruptLine = isr.msg_sent_line;
        cfg.interruptConfig.traco.typeOfService = isr.type_of_svc;

        IfxCan_Can_initNode(&tx_, &cfg);
        return Result<void, CanError>::ok();
    }

    [[nodiscard]] Result<void, CanError>
    _init_rx(const CanPortConfig& port,
             const CanIsrConfig&  isr,
             bool                 loopback) noexcept {
        IfxCan_Can_NodeConfig cfg;
        IfxCan_Can_initNodeConfig(&cfg, &base_);

        if (loopback) { cfg.busLoopbackEnabled = TRUE; }
        cfg.nodeId          = IfxCan_NodeId_0;
        cfg.frame.type      = IfxCan_FrameType_receive;

        IfxCan_Can_Pins pins{
            .padDriver  = port.pad_driver,
            .txPin      = port.tx_pin,
            .txPinMode  = port.tx_mode,
            .rxPin      = port.rx_pin,
            .rxPinMode  = port.rx_mode,
        };
        cfg.pins = &pins;

        cfg.filterConfig.messageIdLength                    = IfxCan_MessageIdLength_standard;
        cfg.filterConfig.standardListSize                   = 2;
        cfg.filterConfig.extendedListSize                   = 0;
        cfg.filterConfig.rejectRemoteFramesWithStandardId   = 0;
        cfg.filterConfig.rejectRemoteFramesWithExtendedId   = 0;
        cfg.filterConfig.standardFilterForNonMatchingFrames = IfxCan_NonMatchingFrame_reject;
        cfg.filterConfig.extendedFilterForNonMatchingFrames = IfxCan_NonMatchingFrame_reject;

        cfg.rxConfig.rxMode                    = IfxCan_RxMode_fifo0;
        cfg.rxConfig.rxBufferDataFieldSize     = IfxCan_DataFieldSize_8;
        cfg.rxConfig.rxFifo0DataFieldSize      = IfxCan_DataFieldSize_8;
        cfg.rxConfig.rxFifo1DataFieldSize      = IfxCan_DataFieldSize_8;
        cfg.rxConfig.rxFifo0OperatingMode      = IfxCan_RxFifoMode_blocking;
        cfg.rxConfig.rxFifo1OperatingMode      = IfxCan_RxFifoMode_blocking;
        cfg.rxConfig.rxFifo0WatermarkLevel     = 0;
        cfg.rxConfig.rxFifo1WatermarkLevel     = 0;
        cfg.rxConfig.rxFifo0Size               = 32;
        cfg.rxConfig.rxFifo1Size               = 0;

        cfg.interruptConfig.rxFifo0NewMessageEnabled = TRUE;
        cfg.interruptConfig.rxf0n.priority      = to_underlying(isr.msg_rcvd_prio);
        cfg.interruptConfig.rxf0n.interruptLine = isr.msg_rcvd_line;
        cfg.interruptConfig.rxf0n.typeOfService = isr.type_of_svc;

        cfg.interruptConfig.rxFifo0MessageLostEnabled = TRUE;
        cfg.interruptConfig.alrt.priority      = to_underlying(isr.msg_lost_prio);
        cfg.interruptConfig.alrt.interruptLine = isr.msg_lost_line;
        cfg.interruptConfig.alrt.typeOfService = isr.type_of_svc;

        cfg.interruptConfig.protocolErrorDataEnabled = TRUE;
        cfg.interruptConfig.loi.priority      = to_underlying(isr.comm_err_prio);
        cfg.interruptConfig.loi.interruptLine = isr.comm_err_line;
        cfg.interruptConfig.loi.typeOfService = isr.type_of_svc;

        IfxCan_Can_initNode(&rx_, &cfg);
        return Result<void, CanError>::ok();
    }

    void _set_filter(std::uint32_t from_id, std::uint32_t to_id) noexcept {
        IfxCan_Filter f{
            .number               = 0,
            .elementConfiguration = IfxCan_FilterElementConfiguration_storeInRxFifo0,
            .type                 = IfxCan_FilterType_range,
            .id1                  = from_id,
            .id2                  = to_id,
        };
        IfxCan_Can_setStandardFilter(&rx_, &f);
        IfxCan_Can_setExtendedFilter(&rx_, &f);
    }

    void _install_isrs(void (*sent_fn)(),  IsrPriority sent_prio,
                       void (*rcvd_fn)(),  IsrPriority rcvd_prio,
                       void (*lost_fn)(),  IsrPriority lost_prio,
                       void (*error_fn)(), IsrPriority err_prio) noexcept {
        IfxCpu_Irq_installInterruptHandler(
            reinterpret_cast<void*>(sent_fn),  to_underlying(sent_prio));
        IfxCpu_Irq_installInterruptHandler(
            reinterpret_cast<void*>(rcvd_fn),  to_underlying(rcvd_prio));
        IfxCpu_Irq_installInterruptHandler(
            reinterpret_cast<void*>(lost_fn),  to_underlying(lost_prio));
        IfxCpu_Irq_installInterruptHandler(
            reinterpret_cast<void*>(error_fn), to_underlying(err_prio));
        enableInterrupts();
    }

    void _wait_until_sync() noexcept {
        CanError last{CanError::Ok};
        while (!IfxCan_Can_isNodeSynchronized(&rx_)) {
            auto raw  = static_cast<std::uint8_t>(
                IfxCan_Node_getLastErroCodeStatus(rx_.node));
            auto cur  = static_cast<CanError>(raw);
            if (cur != last) {
                last = cur;
                _print_error(cur);
            }
            waitTime(IfxStm_getTicksFromMilliseconds(BSP_DEFAULT_TIMER, 1000));
        }
    }

public:
    CanDevice(const CanDevice&)            = delete;
    CanDevice& operator=(const CanDevice&) = delete;
    CanDevice(CanDevice&&)                 = delete;
    CanDevice& operator=(CanDevice&&)      = delete;

    [[nodiscard]] static CanDevice& instance() noexcept {
        static CanDevice inst;
        return inst;
    }

    // -----------------------------------------------------------------------
    // init — configure hardware, install ISRs, wait for bus sync
    //
    // Parameters:
    //   port      — pin / module configuration (use kDefaultCanPortConfig)
    //   isr       — interrupt priority assignments
    //   loopback  — enable internal loopback (no physical bus required)
    //   sent_fn / rcvd_fn / lost_fn / error_fn — extern "C" ISR functions
    //     registered via IfxCpu_Irq_installInterruptHandler
    // -----------------------------------------------------------------------

    [[nodiscard]] Result<void, CanError>
    init(const CanPortConfig& port,
         const CanIsrConfig&  isr,
         bool                 loopback,
         void (*sent_fn)(),   void (*rcvd_fn)(),
         void (*lost_fn)(),   void (*error_fn)()) noexcept {

        _init_pins(port);
        led_init(LED_0); led_off(LED_0);
        led_init(LED_1); led_off(LED_1);
        led_init(LED_RGB_R); led_off(LED_RGB_R);
        led_init(LED_RGB_G); led_off(LED_RGB_G);
        led_init(LED_RGB_B); led_off(LED_RGB_B);

        auto r = _init_module(port);
        if (r.is_err()) { return r; }

        r = _init_tx(port, isr, loopback);
        if (r.is_err()) { return r; }

        r = _init_rx(port, isr, loopback);
        if (r.is_err()) { return r; }

        _install_isrs(sent_fn,  isr.msg_sent_prio,
                      rcvd_fn,  isr.msg_rcvd_prio,
                      lost_fn,  isr.msg_lost_prio,
                      error_fn, isr.comm_err_prio);

        _set_filter(0x0000u, 0xffffu);
        _wait_until_sync();

        return Result<void, CanError>::ok();
    }

    // -----------------------------------------------------------------------
    // send — transmit a CAN frame; retries while TX buffer is busy
    // -----------------------------------------------------------------------

    [[nodiscard]] Result<void, CanError>
    send(const CanFrame& frame) noexcept {
        IfxCan_Message header;
        std::uint32_t  payload[2];

        IfxCan_Can_initMessage(&header);
        header.storeInTxFifoQueue  = TRUE;
        header.frameMode           = IfxCan_FrameMode_standard;
        header.messageIdLength     = IfxCan_MessageIdLength_standard;
        header.dataLengthCode      =
            IfxCan_Node_getCodeFromDataLengthInBytes(frame.len);
        header.messageId = to_underlying(frame.can_id);

        payload[0] = static_cast<std::uint32_t>(frame.data[0])
                   | (static_cast<std::uint32_t>(frame.data[1]) << 8u)
                   | (static_cast<std::uint32_t>(frame.data[2]) << 16u)
                   | (static_cast<std::uint32_t>(frame.data[3]) << 24u);
        payload[1] = static_cast<std::uint32_t>(frame.data[4])
                   | (static_cast<std::uint32_t>(frame.data[5]) << 8u)
                   | (static_cast<std::uint32_t>(frame.data[6]) << 16u)
                   | (static_cast<std::uint32_t>(frame.data[7]) << 24u);

        IfxCan_Status status;
        do {
            status = IfxCan_Can_sendMessage(&tx_, &header, payload);
        } while (status == IfxCan_Status_notSentBusy);

        _print_frame("TX", frame);
        return Result<void, CanError>::ok();
    }

    // -----------------------------------------------------------------------
    // recv — read one frame from the RX FIFO
    // -----------------------------------------------------------------------

    [[nodiscard]] Result<CanFrame, CanError> recv() noexcept {
        IfxCan_Message header;
        std::uint32_t  payload[2];

        IfxCan_Can_initMessage(&header);
        header.frameMode       = IfxCan_FrameMode_standard;
        header.messageIdLength = IfxCan_MessageIdLength_standard;
        header.readFromRxFifo0 = TRUE;

        IfxCan_Can_readMessage(&rx_, &header, payload);

        CanFrame frame{};
        frame.can_id  = CanId{header.messageId};
        frame.len     = IfxCan_Node_getDataLengthInBytes(header.dataLengthCode);
        frame.data[0] = static_cast<std::uint8_t>(payload[0]);
        frame.data[1] = static_cast<std::uint8_t>(payload[0] >> 8u);
        frame.data[2] = static_cast<std::uint8_t>(payload[0] >> 16u);
        frame.data[3] = static_cast<std::uint8_t>(payload[0] >> 24u);
        frame.data[4] = static_cast<std::uint8_t>(payload[1]);
        frame.data[5] = static_cast<std::uint8_t>(payload[1] >> 8u);
        frame.data[6] = static_cast<std::uint8_t>(payload[1] >> 16u);
        frame.data[7] = static_cast<std::uint8_t>(payload[1] >> 24u);

        _print_frame("RX", frame);
        return Result<CanFrame, CanError>::ok(frame);
    }

    // -----------------------------------------------------------------------
    // ISR callbacks — called from extern "C" interrupt handlers
    // -----------------------------------------------------------------------

    void on_sent() noexcept {
        relaxed_inc(stats_.sent);
        led_toggle(LED_0);
        IfxCan_Node_clearInterruptFlag(tx_.node, IfxCan_Interrupt_transmissionCompleted);
    }

    void on_received() noexcept {
        // Read frame and discard here; application typically calls recv() from
        // within on_received() or polls in the main loop.
        CanFrame frame{};
        recv(); // side-effect: prints to UART via _print_frame
        relaxed_inc(stats_.received);
        led_toggle(LED_1);
        IfxCan_Node_clearInterruptFlag(rx_.node, IfxCan_Interrupt_rxFifo0NewMessage);
        (void)frame;
    }

    void on_lost() noexcept {
        relaxed_inc(stats_.lost);
        led_toggle(LED_RGB_R);
        IfxCan_Node_clearInterruptFlag(rx_.node, IfxCan_Interrupt_rxFifo0MessageLost);
    }

    void on_error() noexcept {
        auto raw  = static_cast<std::uint8_t>(
            IfxCan_Node_getLastErroCodeStatus(rx_.node));
        auto cur  = static_cast<CanError>(raw);
        auto prev = stats_.last_error.exchange(cur, std::memory_order_relaxed);
        if (cur != prev) {
            _print_error(cur);
            if (cur != CanError::Ok) {
                led_off(LED_RGB_G);
                led_toggle(LED_RGB_R);
            } else {
                led_off(LED_RGB_R);
                led_toggle(LED_RGB_G);
            }
        }
        IfxCan_Node_clearInterruptFlag(rx_.node, IfxCan_Interrupt_protocolErrorData);
    }

    // -----------------------------------------------------------------------
    // Accessors
    // -----------------------------------------------------------------------

    [[nodiscard]] const CanStats& stats() const noexcept { return stats_; }
};

// CanDevice::_putc forwards to SerialDevice — defined after SerialDevice is known.
// Include Serial.hpp before Can.hpp if you need this in the same TU, or define
// it in a .cpp file:
//
//   #include <infineon/cpp20/Serial.hpp>
//   void CanDevice::_putc(uint8_t c) noexcept {
//       SerialDevice::instance().putc(c);
//   }

} // namespace ifx
