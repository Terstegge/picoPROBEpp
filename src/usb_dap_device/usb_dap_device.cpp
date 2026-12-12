///////////////////////////////////////////////////////////////
// SPDX-License-Identifier: MIT
// SPDX-FileCopyrightText: 2026 Andreas Terstegge
//
// This file is part of picoPROBE++
// A CMSIS-DAP v2 firmware for RP2040/RP2350 based debug probes
///////////////////////////////////////////////////////////////

#include "usb_critical_guard.h"
#include "usb_dap_device.h"
#include "usb_structs.h"

using namespace TUPP;
using enum bInterfaceClass_t;
using enum bInterfaceSubClass_t;
using enum bInterfaceProtocol_t;
using enum ep_attributes_t;
using enum direction_t;

// The DAP protocol is packet-oriented, meaning it follows a strict
// send-receive pattern. Therefore, USB flow control using STALL is
// not necessary here. To improve the USB throughput, the debugger
// can configure the DAP_MAX_PACKET_COUNT, which means that the
// debugger can store this amount of USB packet without processing
// them. The host can send up to this number of DAP request packets
// without waiting for the response.

usb_dap_device::usb_dap_device( usb_device_controller & controller,
                                usb_configuration & configuration,
                                DAP_Protocol & dap)
    : task("USB DAP Device")
    , interface_dap(_if_dap)
    , _dap(dap)
    , _configuration(configuration) {
    TUPP_LOG(LOG_DEBUG, "usb_dap_device() @%x", this);

    static_assert(sizeof(usb_buf_t::data) >= DAP_MAX_PACKET_SIZE,
                  "usb_buf_t::data is smaller than DAP_MAX_PACKET_SIZE!");

    // USB interface descriptors config
    _if_dap.set_bInterfaceClass    (IF_CLASS_VENDOR_SPECIFIC);
    _if_dap.set_bInterfaceSubClass (IF_SUBCLASS_NONE);
    _if_dap.set_bInterfaceProtocol (IF_PROTOCOL_NONE);
    _if_dap.set_InterfaceName      ("CMSIS-DAP v2 Interface");

    // USB endpoints
    _ep_dap_out = controller.create_endpoint(_if_dap, DIR_OUT, TRANS_BULK);
    _ep_dap_in  = controller.create_endpoint(_if_dap, DIR_IN,  TRANS_BULK);

    // Prepare new request to receive a DAP request
    _ep_dap_out->start_transfer(_buffer_out.data, DAP_MAX_PACKET_SIZE);

    // Endpoint OUT handler -> A new DAP request arrived!
    _ep_dap_out->data_handler = [&](const uint8_t *buf, const uint16_t len) {
        usb_critical_guard guard(controller);

        // Ignore zero-length packets and check for DAP TransferAbort
        if (len > 0 && !_dap.check_for_transfer_abort(buf)) {
            // Copy the buffer into the FIFO
            _buffer_out.len = len;
            const bool stored = _received_data.put(_buffer_out);
            assert(stored);
            // Trigger our run() method to process the request
            _data_sem.signal();
        }

        // Only re-arm OUT endpoint if FIFO still has space;
        // otherwise USB hardware automatically replies with
        // NAK until run() frees space.
        if (_received_data.available_put() > 0) {
            _ep_dap_out->start_transfer(_buffer_out.data, DAP_MAX_PACKET_SIZE);
        }
    };

    // Endpoint IN handler -> Previous DAP response transfer finished!
    _ep_dap_in->data_handler = [&](const uint8_t *, uint16_t) {
        if (_transmit_data.available_get() > 0) {
            _data_sem.signal();
        }
    };
}

void usb_dap_device::run() {
    TUPP_LOG(LOG_DEBUG, "run()");
    while (true) {
        // Process a DAP request if available
        if (_received_data.available_get()) {
            _received_data.get(_request);

            // Re-arm OUT endpoint if it was paused due to a full RX FIFO
            if (!_ep_dap_out->is_active() && (_received_data.available_put() > 0)) {
                _ep_dap_out->start_transfer(_buffer_out.data, DAP_MAX_PACKET_SIZE);
            }

            // Process the CMSIS DAP request
            auto ret = _dap.process_request(_request, _response);

            // Check if all the request bytes were consumed.
            if (ret.request_consumed != _request.len) {
                TUPP_LOG(LOG_WARNING, "DAP request size was %d, only %d bytes consumed!",
                         _request.len, ret.request_consumed);
            }
            // Store response
            if (!_transmit_data.put(_response)) {
                TUPP_LOG(LOG_ERROR, "Could not store DAP response in FIFO!");
            }
        }

        // Send a DAP response if available
        if (_transmit_data.available_get() && !_ep_dap_in->is_active()) {
            _transmit_data.get(_buffer_in);
            _ep_dap_in->start_transfer(_buffer_in.data, _buffer_in.len, true);
        }

        // Sleep until a new request arrives or a queued response can be sent
        const bool rx_empty   = (_received_data.available_get() == 0);
        const bool tx_stalled = (_transmit_data.available_get() == 0) ||
                                _ep_dap_in->is_active();
        if (rx_empty && tx_stalled) {
            _data_sem.wait(100);
        }
    }
}
