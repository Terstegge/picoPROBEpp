///////////////////////////////////////////////////////////////
// SPDX-License-Identifier: MIT
// SPDX-FileCopyrightText: 2026 Andreas Terstegge
//
// This file is part of picoPULSE++
// A logic analyzer firmware for RP2040/RP2350 based boards
///////////////////////////////////////////////////////////////

#include "usb_la_device.h"
#include "usb_log.h"
#include <cstring>

using namespace TUPP;
using enum bInterfaceClass_t;
using enum bInterfaceSubClass_t;
using enum bInterfaceProtocol_t;
using enum ep_attributes_t;
using enum direction_t;

usb_la_device::usb_la_device(usb_device_controller & controller,
                             usb_configuration & configuration)
    : task("USB LA Device")
    , interface_association(_assoc)
    , interface_control(_if_ctrl)
    , interface_data(_if_data)
    , _controller(controller)
    , _configuration(configuration)
{
    TUPP_LOG(LOG_DEBUG, "usb_la_device() @%x", this);
    // Set up the CDC-ACM descriptor tree
    _assoc.set_bFunctionClass      (IF_CLASS_CDC);
    _assoc.set_bFunctionSubClass   (IF_SUBCLASS_ABSTRACT_CONTROL_MODEL);
    _assoc.set_bFunctionProtocol   (IF_PROTOCOL_NONE);
    _assoc.set_FunctionName        ("picoPULSE++ Logic Analyzer");

    _if_ctrl.set_bInterfaceClass   (IF_CLASS_CDC);
    _if_ctrl.set_bInterfaceSubClass(IF_SUBCLASS_ABSTRACT_CONTROL_MODEL);
    _if_ctrl.set_bInterfaceProtocol(IF_PROTOCOL_NONE);
    _if_ctrl.set_InterfaceName     ("CDC-ACM picoPULSE++");

    _if_data.set_bInterfaceClass   (IF_CLASS_CDC_DATA);
    _if_data.set_bInterfaceProtocol(IF_PROTOCOL_NONE);

    _header_fd.set_bcdCDC(0x0120);
    _call_mgmt_fd.set_bmCapabilities({
        .handle_call_management         = 0,
        .call_management_via_data_class = 0
    });
    _call_mgmt_fd.set_bDataInterface(_if_data.descriptor.bInterfaceNumber);

    _acm_fd.set_bmCapabilities({
        .comm_feature_support       = 0,
        .line_coding_support        = 1,
        .send_break_support         = 1,
        .network_connection_support = 0
    });

    _union_fd.set_bControlInterface     (_if_ctrl.descriptor.bInterfaceNumber);
    _union_fd.set_bSubordinateInterface0(_if_data.descriptor.bInterfaceNumber);

    // Create endpoints
    _ep_data_in  = controller.create_endpoint(_if_data, DIR_IN,  TRANS_BULK);
    _ep_data_out = controller.create_endpoint(_if_data, DIR_OUT, TRANS_BULK);
    _ep_ctrl_in  = controller.create_endpoint(_if_ctrl, DIR_IN,  TRANS_INTERRUPT);

    // Trigger a transfer to receive the first data items from the host
    _ep_data_out->start_transfer(_buffer_out, _ep_data_out->descriptor.wMaxPacketSize);

    // IN-handler: Signal semaphore when transfer has completed
    _ep_data_in->data_handler = [&](uint8_t *, uint16_t) {
        _ep_in_free_sem.signal();
    };

    // OUT-handler: Copy incoming data to the RX FIFO and trigger a new transfer
    _ep_data_out->data_handler = [&](const uint8_t *buf, const uint16_t len) {
        for (int i = 0; i < len; ++i) {
            if (_rx_fifo.put(buf[i])) {
                _rx_sem.signal();
            }
        }
        _ep_data_out->start_transfer(_buffer_out, _ep_data_out->descriptor.wMaxPacketSize);
    };

    // Dummy handler for CDC control requests.
    _if_ctrl.setup_handler = [&](const setup_packet_t *pkt) {
        switch(pkt->bRequest) {
            case bRequest_t::REQ_CDC_SET_LINE_CODING:
                controller.handler = [&](const uint8_t *, uint16_t) {};
                controller._ep0_out->start_transfer(
                    reinterpret_cast<uint8_t *>(&_line_coding),
                    sizeof(_line_coding)
                );
                break;
            case bRequest_t::REQ_CDC_GET_LINE_CODING:
                controller._ep0_in->start_transfer(
                    reinterpret_cast<uint8_t *>(&_line_coding),
                    sizeof(_line_coding)
                );
                break;
            case bRequest_t::REQ_CDC_SET_CONTROL_LINE_STATE:
            case bRequest_t::REQ_CDC_SEND_BREAK:
                controller._ep0_in->send_zlp_data1();
                break;
            default:
                controller._ep0_in->send_stall(true);
                controller._ep0_out->send_stall(true);
        }
    };
}

char usb_la_device::getc() {
    TUPP_LOG(LOG_DEBUG, "getc()");
    uint8_t c = 0;
    while (!_rx_fifo.get(c)) {
        _rx_sem.wait();
    }
    return static_cast<char>(c);
}

uint16_t usb_la_device::available() const {
    TUPP_LOG(LOG_DEBUG, "available()");
    return _rx_fifo.available_get();
}

void usb_la_device::_send_blocking(const uint8_t * data, const size_t len) const {
    _ep_in_free_sem.wait();
    _controller.enter_critical();
    _ep_data_in->start_transfer(const_cast<uint8_t *>(data), len);
    _controller.leave_critical();
}

void usb_la_device::write_response(const char * str) const {
    TUPP_LOG(LOG_DEBUG, "write_response(\"%s\")", str);
    if (!str || *str == '\0') return;
    _send_blocking(reinterpret_cast<const uint8_t *>(str), strlen(str));
}

void usb_la_device::write_response(const char c) const {
    TUPP_LOG(LOG_DEBUG, "write_response('%c')", c);
    _ep_in_free_sem.wait();
    static char buf[2];
    buf[0] = c;
    buf[1] = '\0';
    _controller.enter_critical();
    _ep_data_in->start_transfer(reinterpret_cast<uint8_t *>(buf), 1);
    _controller.leave_critical();
}

bool usb_la_device::queue_block(uint8_t* data, const size_t len) {
    TUPP_LOG(LOG_DEBUG, "queue_block(len: %u)", len);
    const la_block_t block = {data, len};
    const bool success = _transmit_queue.put(block);
    if (success) {
        _tx_sem.signal();
    }
    return success;
}

void usb_la_device::set_dcd_dtr(const bool dcd, const bool dsr) {
    TUPP_LOG(LOG_DEBUG, "set_dcd_dtr(%d, %d)", dcd, dsr);
    while (true) {
        _controller.enter_critical();
        if (!_ep_ctrl_in->is_active()) {
            _serial_state.wIndex = _if_ctrl.descriptor.bInterfaceNumber;
            _serial_state.bmUartState.bRxCarrier_DCD = dcd;
            _serial_state.bmUartState.bTxCarrier_DSR = dsr;
            _ep_ctrl_in->start_transfer(reinterpret_cast<uint8_t *>(&_serial_state),
                                        sizeof(_serial_state));
            _controller.leave_critical();
            break;
        }
        _controller.leave_critical();
        sleep_ms(50);
    }
}

[[noreturn]] void usb_la_device::run() {
    la_block_t current_block;
    while (true) {
        // Sleep until a sample block is queued
        _tx_sem.wait();
        while (_transmit_queue.get(current_block)) {
            _send_blocking(current_block.data, current_block.len);
        }
    }
}
