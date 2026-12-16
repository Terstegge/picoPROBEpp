///////////////////////////////////////////////////////////////
// SPDX-License-Identifier: MIT
// SPDX-FileCopyrightText: 2026 Andreas Terstegge
//
// This file is part of picoPULSE++
// A logic analyzer firmware for RP2040/RP2350 based boards
///////////////////////////////////////////////////////////////

/// @file LA_protocol.cpp
/// @brief Command parser and state machine for the
///        sigrok/PulseView Logic Analyzer protocol.

#include "LA_protocol.h"
#include "usb_log.h"
#include <cstring>
#include <cstdio>
#include <cstdlib>

LA_protocol::LA_protocol(usb_la_device & usb)
    : task("LA Protocol")
    , _usb(usb) {
    // Forward prepared RLE or mixed-signal sample
    // blocks from Core 1 to the USB TX queue
    _capture.data_handler = [&](uint8_t * data, const size_t len) {
        _usb.queue_block(data, len);
        _total_bytes_sent += len;
    };
}

[[noreturn]] void LA_protocol::run() {
    while (true) {
        size_t cmd_index {0};
        char   c {0};
        bool   cmd_received {false};

        // Read a new command line (terminated by \r or \n, except
        // single-char '*' and '+', which are processed immediately)
        do {
            c = _usb.getc();
            switch (c) {
                case '*':   // Immediate reset without line ending
                case '+':   // Immediate abort without line ending
                    _cmd_str[cmd_index++] = c;
                    _cmd_str[cmd_index]   = 0;
                    cmd_received = true;
                    break;
                case '\r':  // Line end -> terminate command string
                case '\n':
                    _cmd_str[cmd_index] = 0;
                    cmd_received = true;
                    break;
                default:
                    if (cmd_index < _cmd_str.size() - 1) {
                        _cmd_str[cmd_index++] = c;
                    } else {
                        TUPP_LOG(LOG_ERROR, "Command buffer overflow!");
                        cmd_index = 0;
                    }
            }
        } while (!cmd_received || cmd_index == 0);

        // Set the default acknowledgement response (terminated with \n)
        strcpy(_resp_str.data(), "*\n");
        bool send_response = true;

        // Process the command in _cmd_str
        switch (_cmd_str[0]) {
            // *: Reset device state (no response)
            case '*': {
                TUPP_LOG(LOG_INFO, "Received * -> Reset");
                send_response = false;
                _capture.abort();
                reset();
                break;
            }

            // +: Abort active acquisition (no response)
            case '+': {
                TUPP_LOG(LOG_INFO, "Received + -> Abort");
                send_response = false;
                _capture.abort();
                reset();
                break;
            }

            // i: Report device identification and capabilities
            // Reply format: picoPULSE++,A<a>,B<b>,D<d>,V<v>\n
            //  a : Number of analog channels
            //  b : Bytes per analog sample (2 = 12-bit encoded as two 7-bit bytes)
            //  d : Number of digital channels
            //  v : Protocol version (1)
            case 'i': {
                snprintf(_resp_str.data(), _resp_str.size(),
                         "picoPULSE++,A%d,B%d,D%d,V%d\n",
                         LA_A_CHANNEL_COUNT, 2, LA_D_CHANNEL_COUNT, 1);
                break;
            }

            // v: Report device metadata
            // Reply format: <vendor>,<model>,<version>,<serial_num>\n
            case 'v': {
                snprintf(_resp_str.data(), _resp_str.size(),
                         "%s,%s,%s,%s\n",
                         "FH Aachen", "picoPULSE++ (RP2040)", "0.1",
                         _serial ? _serial : "0000");
                break;
            }

            // n: Report channel name
            // Format: n<A|D>,<ch>\n -> Reply: A<gpio>\n or D<gpio>\n
            case 'n': {
                const char type = _cmd_str[1];
                char * comma = strchr(_cmd_str.data() + 1, ',');
                if (!comma || (type != 'A' && type != 'D')) {
                    strcpy(_resp_str.data(), "!1\n");
                    break;
                }
                char * endptr = nullptr;
                unsigned long channel = strtoul(comma + 1, &endptr, 10);
                if (endptr == comma + 1 || *endptr != '\0') {
                    strcpy(_resp_str.data(), "!1\n");
                    break;
                }
                if (type == 'A' && channel < LA_A_CHANNEL_COUNT) {
                    snprintf(_resp_str.data(), _resp_str.size(),
                             "A%lu\n", channel + LA_A_CHANNEL_START);
                } else if (type == 'D' && channel < LA_D_CHANNEL_COUNT) {
                    snprintf(_resp_str.data(), _resp_str.size(),
                             "D%lu\n", channel + LA_D_CHANNEL_START);
                } else {
                    strcpy(_resp_str.data(), "!1\n");
                }
                break;
            }

            // a: Report analog scale and offset in microvolts
            // Format: a<ch>\n -> Reply: <uV per LSB>,<offset in uV>\n
            case 'a': {
                char * endptr = nullptr;
                unsigned long channel = strtoul(_cmd_str.data() + 1, &endptr, 10);
                if (endptr == _cmd_str.data() + 1 || *endptr != '\0' ||
                    channel >= LA_A_CHANNEL_COUNT) {
                    strcpy(_resp_str.data(), "!1\n");
                    break;
                }
                // 3.3 V / 4096 (12-bit ADC) = 805.66 uV per LSB, 0 V offset
                snprintf(_resp_str.data(), _resp_str.size(), "%d,%d\n", 806, 0);
                break;
            }

            // m: Query dynamic limits for active channel masks
            // Format: m<a_mask_hex>,<d_mask_hex>\n
            // Reply:  <min_r>,<max_stream>,<max_bulk>,<max_samples>\n
            case 'm': {
                const char * comma = strchr(_cmd_str.data() + 1, ',');
                if (!comma) {
                    TUPP_LOG(LOG_ERROR, "Invalid m command: %s", _cmd_str.data());
                    strcpy(_resp_str.data(), "!1\n");
                    break;
                }
                char * end_a = nullptr;
                char * end_d = nullptr;
                uint32_t a_mask = strtoul(_cmd_str.data() + 1, &end_a, 16);
                uint32_t d_mask = strtoul(comma + 1, &end_d, 16);

                if (end_a == _cmd_str.data() + 1 || end_a != comma ||
                    end_d == comma + 1 || *end_d != '\0') {
                    strcpy(_resp_str.data(), "!1\n");
                    break;
                }

                uint64_t min_r = 0, max_stream = 0, max_bulk = 0, max_samples = 0;
                _capture.get_limits(static_cast<uint8_t>(a_mask), d_mask,
                                    min_r, max_stream, max_bulk, max_samples);

                snprintf(_resp_str.data(), _resp_str.size(),
                         "%lu,%lu,%lu,%lu\n",
                         static_cast<unsigned long>(min_r),
                         static_cast<unsigned long>(max_stream),
                         static_cast<unsigned long>(max_bulk),
                         static_cast<unsigned long>(max_samples));
                break;
            }

            // r: Query base sample rate by index
            // Format: r<idx>\n -> Reply: <rate_hz>\n or 0\n (end of list)
            case 'r': {
                char * endptr = nullptr;
                size_t idx = strtoul(_cmd_str.data() + 1, &endptr, 10);
                if (endptr == _cmd_str.data() + 1 || *endptr != '\0') {
                    strcpy(_resp_str.data(), "!1\n");
                    break;
                }
                uint64_t rate = _capture.get_base_samplerate(idx);
                snprintf(_resp_str.data(), _resp_str.size(),
                         "%lu\n", static_cast<unsigned long>(rate));
                break;
            }

            // D: Set digital channel bitmask (hex)
            // Format: D<mask_hex>\n -> Reply: *\n or !1\n
            case 'D': {
                char * endptr = nullptr;
                uint32_t mask = strtoul(_cmd_str.data() + 1, &endptr, 16);
                constexpr uint32_t valid_mask = (LA_D_CHANNEL_COUNT >= 32)
                    ? 0xFFFFFFFFu
                    : ((1u << LA_D_CHANNEL_COUNT) - 1u);

                if (endptr == _cmd_str.data() + 1 || *endptr != '\0' ||
                    (mask & ~valid_mask) != 0) {
                    TUPP_LOG(LOG_ERROR, "Invalid digital mask: %s", _cmd_str.data());
                    strcpy(_resp_str.data(), "!1\n");
                    break;
                }
                _capture_config.digital_channels_mask = mask;
                TUPP_LOG(LOG_INFO, "Digital mask set to: 0x%x", mask);
                break;
            }

            // A: Set analog channel bitmask (hex)
            // Format: A<mask_hex>\n -> Reply: *\n or !1\n
            case 'A': {
                char * endptr = nullptr;
                uint32_t mask = strtoul(_cmd_str.data() + 1, &endptr, 16);
                constexpr uint32_t valid_mask = (LA_A_CHANNEL_COUNT >= 32)
                    ? 0xFFFFFFFFu
                    : ((1u << LA_A_CHANNEL_COUNT) - 1u);

                if (endptr == _cmd_str.data() + 1 || *endptr != '\0' ||
                    (mask & ~valid_mask) != 0) {
                    TUPP_LOG(LOG_ERROR, "Invalid analog mask: %s", _cmd_str.data());
                    strcpy(_resp_str.data(), "!1\n");
                    break;
                }
                _capture_config.analog_channels_mask = static_cast<uint8_t>(mask);
                TUPP_LOG(LOG_INFO, "Analog mask set to: 0x%x", mask);
                break;
            }

            // R: Set sample rate in Hz
            // Format: R<rate>\n -> Reply: <actual_rate>\n
            case 'R': {
                char * endptr = nullptr;
                uint32_t rate = strtoul(_cmd_str.data() + 1, &endptr, 10);
                if (endptr == _cmd_str.data() + 1 || *endptr != '\0' || rate == 0) {
                    strcpy(_resp_str.data(), "!1\n");
                    break;
                }
                _capture.set_sample_rate(&_capture_config, rate);
                snprintf(_resp_str.data(), _resp_str.size(),
                         "%lu\n", static_cast<unsigned long>(_capture_config.sample_rate));
                TUPP_LOG(LOG_INFO, "Sample rate requested: %u, actual: %u Hz",
                         static_cast<unsigned int>(rate),
                         static_cast<unsigned int>(_capture_config.sample_rate));
                break;
            }

            // L: Set post-trigger sample limit
            // Format: L<#samples>\n -> Reply: *\n
            case 'L': {
                char * endptr = nullptr;
                uint32_t limit = strtoul(_cmd_str.data() + 1, &endptr, 10);
                if (endptr == _cmd_str.data() + 1 || *endptr != '\0') {
                    strcpy(_resp_str.data(), "!1\n");
                    break;
                }
                _capture_config.post_trigger_samples = limit;
                TUPP_LOG(LOG_INFO, "Sample limit set to: %u",
                         static_cast<unsigned int>(limit));
                break;
            }

            // P: Set pre-trigger sample count
            // Format: P<#samples>\n -> Reply: *\n
            case 'P': {
                char * endptr = nullptr;
                uint32_t count = strtoul(_cmd_str.data() + 1, &endptr, 10);
                if (endptr == _cmd_str.data() + 1 || *endptr != '\0') {
                    strcpy(_resp_str.data(), "!1\n");
                    break;
                }
                _capture_config.pre_trigger_samples = count;
                TUPP_LOG(LOG_INFO, "Pre-trigger samples set to: %u",
                         static_cast<unsigned int>(count));
                break;
            }

            // T: Configure a hardware trigger condition
            // Format: T<type>,<ch>\n
            //   type: 0=LOW, 1=HIGH, 2=RISING, 3=FALLING, 4=EDGE
            //   ch:   digital channel index
            case 'T': {
                const char * comma = strchr(_cmd_str.data() + 1, ',');
                if (!comma) {
                    strcpy(_resp_str.data(), "!1\n");
                    break;
                }
                char * end_type = nullptr;
                char * end_ch   = nullptr;
                unsigned long trig_type = strtoul(_cmd_str.data() + 1, &end_type, 10);
                unsigned long channel   = strtoul(comma + 1, &end_ch, 10);

                if (end_type == _cmd_str.data() + 1 || end_type != comma ||
                    end_ch == comma + 1 || *end_ch != '\0' ||
                    channel >= LA_D_CHANNEL_COUNT || _trigger_stage >= LA_D_CHANNEL_COUNT) {
                    TUPP_LOG(LOG_ERROR, "Invalid trigger params: ch=%u stage=%u",
                             static_cast<unsigned int>(channel), _trigger_stage);
                    strcpy(_resp_str.data(), "!1\n");
                    break;
                }

                switch (trig_type) {
                    case 0:
                        TUPP_LOG(LOG_INFO, "Trigger LOW ch %u stage %u",
                                 static_cast<unsigned int>(channel), _trigger_stage);
                        _capture_config.trigger_stages[_trigger_stage].set(
                            LEVEL_LOW, channel + LA_D_CHANNEL_START);
                        break;
                    case 1:
                        TUPP_LOG(LOG_INFO, "Trigger HIGH ch %u stage %u",
                                 static_cast<unsigned int>(channel), _trigger_stage);
                        _capture_config.trigger_stages[_trigger_stage].set(
                            LEVEL_HIGH, channel + LA_D_CHANNEL_START);
                        break;
                    case 2:
                        if (_capture_config.trigger_stages[_trigger_stage].is_set()) {
                            _trigger_stage++;
                        }
                        if (_trigger_stage < LA_D_CHANNEL_COUNT) {
                            TUPP_LOG(LOG_INFO, "Trigger RISING ch %u stage %u",
                                     static_cast<unsigned int>(channel), _trigger_stage);
                            _capture_config.trigger_stages[_trigger_stage++].set(
                                RISING, channel + LA_D_CHANNEL_START);
                        } else {
                            strcpy(_resp_str.data(), "!1\n");
                        }
                        break;
                    case 3:
                        if (_capture_config.trigger_stages[_trigger_stage].is_set()) {
                            _trigger_stage++;
                        }
                        if (_trigger_stage < LA_D_CHANNEL_COUNT) {
                            TUPP_LOG(LOG_INFO, "Trigger FALLING ch %u stage %u",
                                     static_cast<unsigned int>(channel), _trigger_stage);
                            _capture_config.trigger_stages[_trigger_stage++].set(
                                FALLING, channel + LA_D_CHANNEL_START);
                        } else {
                            strcpy(_resp_str.data(), "!1\n");
                        }
                        break;
                    case 4:
                        if (_capture_config.trigger_stages[_trigger_stage].is_set()) {
                            _trigger_stage++;
                        }
                        if (_trigger_stage < LA_D_CHANNEL_COUNT) {
                            TUPP_LOG(LOG_INFO, "Trigger EDGE ch %u stage %u",
                                     static_cast<unsigned int>(channel), _trigger_stage);
                            _capture_config.trigger_stages[_trigger_stage++].set(
                                EDGE, channel + LA_D_CHANNEL_START);
                        } else {
                            strcpy(_resp_str.data(), "!1\n");
                        }
                        break;
                    default:
                        TUPP_LOG(LOG_ERROR, "Unsupported trigger type %u",
                                 static_cast<unsigned int>(trig_type));
                        strcpy(_resp_str.data(), "!1\n");
                        break;
                }
                break;
            }

            // F: Start untriggered capture
            // C: Start triggered capture
            case 'F':
            case 'C': {
                TUPP_LOG(LOG_INFO, "Start sampling with command %c", _cmd_str[0]);
                send_response = false;
                _capture_config.digital_channels_base = LA_D_CHANNEL_START;
                _capture_config.analog_channel_base   = LA_A_CHANNEL_START;
                _total_bytes_sent = 0;

                if (_capture.start(&_capture_config)) {
                    while (_capture.is_active()) {
                        sleep_ms(5);
                        if (_usb.available()) {
                            char cmd = _usb.getc();
                            TUPP_LOG(LOG_INFO, "Received %c while sampling", cmd);
                            if (cmd == '+' || cmd == '*') {
                                break;
                            }
                        }
                    }
                    _capture.abort();
                    // Wait until all queued sample packets have been transmitted over USB
                    while (_usb.is_tx_busy()) {
                        sleep_ms(1);
                    }
                    // Give the host driver a brief window to drain the final USB packet
                    task::sleep_ms(50);
                    if (_capture.has_overflow()) {
                        _usb.write_response("!\n");
                    } else {
                        snprintf(_resp_str.data(), _resp_str.size(),
                                 "$%u+\n", static_cast<unsigned int>(_total_bytes_sent));
                        TUPP_LOG(LOG_INFO, "Sending final byte count %s", _resp_str.data());
                        _usb.write_response(_resp_str.data());
                    }
                    TUPP_LOG(LOG_INFO, "End sampling");
                } else {
                    TUPP_LOG(LOG_ERROR, "Capture start() failed!");
                    _usb.write_response("!1\n");
                }
                reset();
                break;
            }

            default: {
                TUPP_LOG(LOG_ERROR, "Unsupported command: %s", _cmd_str.data());
                strcpy(_resp_str.data(), "!1\n");
                break;
            }
        }

        if (send_response) {
            TUPP_LOG(LOG_INFO, "%s response: %s", _cmd_str.data(), _resp_str.data());
            _usb.write_response(_resp_str.data());
        }
    }
}

void LA_protocol::reset() {
    _capture_config.digital_channels_mask = 0;
    _capture_config.analog_channels_mask  = 0;
    _total_bytes_sent = 0;
    _trigger_stage    = 0;
    for (auto & t : _capture_config.trigger_stages) {
        t.reset();
    }
}
