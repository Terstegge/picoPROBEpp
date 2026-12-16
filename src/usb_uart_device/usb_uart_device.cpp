///////////////////////////////////////////////////////////////
// SPDX-License-Identifier: MIT
// SPDX-FileCopyrightText: 2026 Andreas Terstegge
//
// This file is part of picoPROBE++
// A CMSIS-DAP v2 firmware for RP2040/RP2350 based debug probes
///////////////////////////////////////////////////////////////

#include <algorithm>
#include <algorithm>
#include "usb_log.h"
#include "usb_uart_device.h"
using namespace CDC;

usb_uart_device::usb_uart_device(usb_device_controller &ctrl,
                                 usb_configuration &conf,
                                 uart_interface &uart)
    : usb_cdc_acm_device(ctrl, conf)
    , task("USB UART Device")
    , _uart(uart) {
    TUPP_LOG(LOG_DEBUG, "usb_uart_device() @%x", this);

    // Set the UART function name in the USB interface association descriptor
    set_FunctionName("Target UART");

    // Disable the UART FIFOs because we have strange problems with them:
    // Testing with a direct UART loopback, the RX interrupts will not be
    // generated when the UART has a full TX FIFO and is sending data all
    // the time. Even polling for received characters does not work.
    // Needs further investigation...
    _uart.enableFIFO(false);

    line_coding_handler = [&](const line_coding_t &lineCoding) {
        // Handle line code changes
        uart_mode_t mode = 0;
        switch (lineCoding.bDataBits) {
            case 7:  mode |= UART::BITS_7; break;
            case 8:  mode |= UART::BITS_8; break;
            default:
                TUPP_LOG(LOG_WARNING, "Wrong UART format, use 8 Bits");
                mode |= UART::BITS_8;
        }
        switch (lineCoding.bParityType) {
            case bParityType_t::PARITY_NONE: mode |= UART::NO_PARITY;   break;
            case bParityType_t::PARITY_EVEN: mode |= UART::EVEN_PARITY; break;
            case bParityType_t::PARITY_ODD:  mode |= UART::ODD_PARITY;  break;
            default:
                TUPP_LOG(LOG_WARNING, "Wrong UART format, use no parity");
                mode |= UART::NO_PARITY;
        }
        switch (lineCoding.bCharFormat) {
            case bCharFormat_t::STOP_BITS_1: mode |= UART::STOPBITS_1; break;
            case bCharFormat_t::STOP_BITS_2: mode |= UART::STOPBITS_2; break;
            default:
                TUPP_LOG(LOG_WARNING, "Wrong UART format, use 1 stop bit");
                mode |= UART::STOPBITS_1;
        }
        _uart.uartMode(mode);
        _uart.setBaudrate(lineCoding.dwDTERate);
    };

    control_line_handler = [&](const bool dtr, const bool rts) {
        TUPP_LOG(LOG_DEBUG, "control_line_handler(%b, %b)", dtr, rts);
        // The DTR control line gives us a hint if there
        // is some application consuming the data on host side
        _dtr = dtr;
        _uart.setDTR(dtr);
        _uart.setRTS(rts);
    };

    break_handler = [&](const uint16_t millis) {
        TUPP_LOG(LOG_DEBUG, "break_handler(%d)", millis);
        _uart.sendBreak(millis);
    };

    received_handler = [&] {
        // We received data from host -> wake up the processing task
        _data_sem.signal();
    };

    transmitted_handler = [&] {
        // USB TX FIFO space freed up -> wake up task if UART data is waiting
        if (_tx_buffer.available_get() > 0) {
            _data_sem.signal();
        }
    };

    _uart.uartAttachIrq([&](const char c) {
        // When DTR is low and host did not send any data recently
        // there might not be any consumer on host side. So simply
        // throw away data in this case.
        if ((_tx_buffer.available_put()) > 0 && is_host_connected()) {
            _tx_buffer.put(c);
            _data_sem.signal();
        }
    });
}

void usb_uart_device::set_dcd_dtr(const bool dcd, const bool dsr) {
    TUPP_LOG(LOG_DEBUG, "set_dcd_dtr(%b, %b)", dcd, dsr);
    // Send DCD and DSR signals to host side
    bmUartState_t uart_state;
    uart_state.bRxCarrier_DCD = dcd;
    uart_state.bTxCarrier_DSR = dsr;
    while (!notify_serial_state(uart_state)) {
        sleep_ms(50);
    }
}

bool usb_uart_device::is_host_connected() {
    if (_dtr) return true;
    if (!_had_host_rx) return false;
    auto now = static_cast<uint32_t>(millis());
    if ((now - _last_host_rx_ms) < TARGET_UART_HOST_ACTIVE_TIMEOUT_MS) {
        return true;
    }
    _had_host_rx = false;
    return false;
}

void usb_uart_device::run() {
    while (true) {
        // Forward data from USB Host to (physical) UART
        size_t len = read(_xfer_buffer, TARGET_UART_BUFFER_SIZE);
        if (len > 0) {
            _last_host_rx_ms = (uint32_t)millis();
            _had_host_rx     = true;
            if (uart_rx_cb) uart_rx_cb();
            for (size_t i = 0; i < len; ++i) {
                _uart.putc(_xfer_buffer[i]);
            }
        }

        // Forward data from (physical) UART to USB Host
        size_t uart_avail = _tx_buffer.available_get();
        if (uart_avail > 0) {
            if (is_host_connected()) {
                size_t to_send = std::min<size_t>(uart_avail, available_write());
                if (to_send > 0) {
                    if (uart_tx_cb) uart_tx_cb();
                    for (size_t i = 0; i < to_send; ++i) {
                        _tx_buffer.get(_xfer_buffer[i]);
                    }
                    write(_xfer_buffer, to_send);
                }
            } else {
                // Host is neither asserting DTR nor active
                // -> discard buffered data
                uint8_t dummy;
                while (_tx_buffer.get(dummy)) {}
            }
        }

        // Sleep until USB RX data arrives, UART RX data arrives,
        // or USB TX buffer space becomes available
        const bool usb_rx_empty   = (available_read() == 0);
        const bool usb_tx_stalled = (_tx_buffer.available_get() == 0) ||
                                    (available_write() == 0);
        if (usb_rx_empty && usb_tx_stalled) {
            _data_sem.wait();
        }
    }
}