///////////////////////////////////////////////////////////////
// SPDX-License-Identifier: MIT
// SPDX-FileCopyrightText: 2026 Andreas Terstegge
//
// This file is part of picoPROBE++
// A CMSIS-DAP v2 firmware for RP2040/RP2350 based debug probes
///////////////////////////////////////////////////////////////

/// @file usb_cdc_acm_adapter.h
/// @brief Wrapper class converting a usb_cdc_acm_device
/// into a uart_data_interface. This allows it to be used
/// e.g. for posix_io character input/output or IRQ-driven
/// serial protocols.

#ifndef USB_CDC_ACM_ADAPTER_H
#define USB_CDC_ACM_ADAPTER_H

#include <cstdint>
#include "semaphore.h"
#include "uart_data_interface.h"
#include "usb_cdc_acm_device.h"
#include "usb_critical_guard.h"
#include "usb_log.h"

/// @brief Convert a usb_cdc_acm_device into a uart_data_interface.
class usb_cdc_acm_adapter : public uart_data_interface {
public:

    /// @brief Construct the CDC ACM adapter.
    /// @param controller USB device controller used to create the endpoints.
    /// @param conf USB configuration the CDC ACM interface is added to.
    usb_cdc_acm_adapter(usb_device_controller & controller,
                        usb_configuration & conf)
        : _controller(controller)
          , _usb_cdc_acm_device(controller, conf) {

        // Use control line handler to detect a host application
        // which consumes the serial data. Also wake up blocked
        // putc() if DTR drops to false.
        _usb_cdc_acm_device.control_line_handler = [&](const bool dtr,
                                                       const bool rts) {
            TUPP_LOG(LOG_DEBUG, "control_line_handler(%b, %b)", dtr, rts);
            _dtr = dtr;
            if (!dtr) {
                _tx_sem.signal();
            }
        };

        // Wake up blocked putc() when USB IN transfer finishes
        _usb_cdc_acm_device.transmitted_handler = [&] {
            _tx_sem.signal();
        };

        // Forward received characters to IRQ callback if enabled,
        // otherwise wake up blocked getc() calls.
        _usb_cdc_acm_device.received_handler = [&] {
            if (_irq_enabled && _rx_callback) {
                uint8_t c {0};
                while (_usb_cdc_acm_device.read(&c, 1) == 1) {
                    _rx_callback(static_cast<char>(c));
                }
            } else {
                _rx_sem.signal();
            }
        };
    }

    /// @brief Check whether received data is available.
    bool available() override {
        return _usb_cdc_acm_device.available_read() > 0;
    }

    /// @brief Read a single character (blocks until data arrives).
    char getc() override {
        uint8_t c {0};
        while (_usb_cdc_acm_device.read(&c, 1) == 0) {
            _rx_sem.wait();
        }
        return c;
    }

    /// @brief Write a single character
    /// (blocks if TX FIFO is full and host is connected).
    void putc(char c) override {
        while (_controller.active_configuration && _dtr) {
            if (_usb_cdc_acm_device.write((uint8_t *)&c, 1) == 1) {
                return;
            }
            _tx_sem.wait();
        }
    }

    /// @brief Attach and enable the RX interrupt handler.
    void uartAttachIrq(function<void(char)> f) override {
        usb_critical_guard guard(_controller);
        _rx_callback = f;
        _irq_enabled = true;
    }

    /// @brief Disable and detach the RX interrupt handler.
    void uartDetachIrq() override {
        usb_critical_guard guard(_controller);
        _irq_enabled = false;
        _rx_callback = nullptr;
    }

    /// @brief Enable the RX interrupt handler.
    void uartEnableIrq() override {
        usb_critical_guard guard(_controller);
        _irq_enabled = true;
    }

    /// @brief Disable the RX interrupt handler.
    void uartDisableIrq() override {
        usb_critical_guard guard(_controller);
        _irq_enabled = false;
    }

private:
    usb_device_controller & _controller;
    usb_cdc_acm_device      _usb_cdc_acm_device;
    volatile bool           _dtr         {false};
    volatile bool           _irq_enabled {false};
    function<void(char)>    _rx_callback {nullptr};
    semaphore               _tx_sem      {0};
    semaphore               _rx_sem      {0};
};

#endif // USB_CDC_ACM_ADAPTER_H