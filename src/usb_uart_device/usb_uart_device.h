///////////////////////////////////////////////////////////////
// SPDX-License-Identifier: MIT
// SPDX-FileCopyrightText: 2026 Andreas Terstegge
//
// This file is part of picoPROBE++
// A CMSIS-DAP v2 firmware for RP2040/RP2350 based debug probes
///////////////////////////////////////////////////////////////

/// @file usb_uart_device.h
/// @brief Connect a CDC ACM device with a UART interface.
///
/// Data coming from the USB device has to be forwarded to the
/// UART object and vice versa, using buffers in both directions.
/// Additionally, the control signals have to be evaluated and
/// forwarded if needed.

#ifndef USB_UART_DEVICE_H
#define USB_UART_DEVICE_H

#include <cstdint>
#include <functional>
#include "config.h"
#include "semaphore.h"
#include "task.h"

#include "usb_fifo.h"
#include "uart_interface.h"
#include "usb_cdc_acm_device.h"
#include "usb_device_controller.h"

/// @brief USB task connecting a CDC ACM device with a (physical) UART.
class usb_uart_device final : public usb_cdc_acm_device, public task {
public:

    /// @brief Construct the UART USB device task.
    /// @note Instantiate before starting the USB device controller.
    /// @param ctrl USB device controller used to create the endpoints.
    /// @param conf USB configuration the CDC ACM interface is added to.
    /// @param uart UART interface the data is forwarded to.
    usb_uart_device(usb_device_controller &ctrl,
                    usb_configuration &conf,
                    uart_interface &uart);

    /// @brief Notify the DCD/DSR state.
    void set_dcd_dtr(bool dcd, bool dsr);

    /// @brief The task code.
    [[noreturn]] void run() override;

    /// @brief Callback methods, which will be called on TX/RX activity.
    ///        This can be used e.g. for LED signalling.
    std::function<void()> uart_tx_cb;
    std::function<void()> uart_rx_cb;

private:
    bool is_host_connected();

    uart_interface &  _uart; /// The UART object to connect to
    volatile bool     _dtr {false};
    volatile bool     _had_host_rx {false};
    volatile uint32_t _last_host_rx_ms {0};
    uint8_t           _xfer_buffer[TARGET_UART_BUFFER_SIZE] {};
    semaphore         _data_sem {0};

    fifo<uint8_t, TARGET_UART_BUFFER_SIZE> _tx_buffer;
};

#endif // USB_UART_DEVICE_H