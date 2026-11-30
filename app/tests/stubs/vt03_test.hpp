#pragma once

#include "bsp_usart.hpp"
#include "crc.hpp"
#include "remoter.hpp"

#include <array>
#include <cmath>
#include <cstring>

namespace test
{
inline bsp::usart::rx_callback uart_rx{};
inline bsp::usart::handle uart_port{};
inline bsp::usart::line_config uart_line{};
inline pnxtypes::status uart_status = pnxtypes::status::ok;
inline unsigned uart_configures = 0;
inline unsigned uart_inits = 0;
inline unsigned uart_starts = 0;
inline unsigned uart_stops = 0;
inline unsigned uart_failed_starts = 0;
inline UINT interrupt_posture = TX_INT_ENABLE;
inline unsigned interrupt_disables = 0;

using vt03_frame = std::array<uint8_t, remotes::vt03::frame_size>;

inline vt03_frame encode_vt03(const remotes::reading& value)
{
    vt03_frame frame{};
    frame[0] = 0xA9;
    frame[1] = 0x53;
    const auto channel = [](float input)
    {
        return static_cast<uint64_t>(std::lround(1024.0f + input * 660.0f));
    };
    const uint64_t controls = channel(value.right_x) | (channel(value.right_y) << 11U) |
                              (channel(value.left_y) << 22U) | (channel(value.left_x) << 33U) |
                              (static_cast<uint64_t>(value.left_sw) << 44U) |
                              (static_cast<uint64_t>(value.pause) << 46U) |
                              (static_cast<uint64_t>(value.fn_1) << 47U) |
                              (static_cast<uint64_t>(value.fn_2) << 48U) |
                              (channel(value.wheel) << 49U) |
                              (static_cast<uint64_t>(value.button) << 60U);
    for (unsigned byte = 0; byte < 8; ++byte)
    {
        frame[2 + byte] = static_cast<uint8_t>(controls >> (byte * 8U));
    }
    const int16_t mouse[]{static_cast<int16_t>(value.mouse_x),
        static_cast<int16_t>(value.mouse_y), static_cast<int16_t>(value.mouse_z)};
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        const auto raw = static_cast<uint16_t>(mouse[axis]);
        frame[10 + 2 * axis] = static_cast<uint8_t>(raw);
        frame[11 + 2 * axis] = static_cast<uint8_t>(raw >> 8U);
    }
    frame[16] = static_cast<uint8_t>(value.mouse_left) |
                (static_cast<uint8_t>(value.mouse_right) << 2U);
    std::memcpy(frame.data() + 17, &value.key, sizeof(value.key));
    crc::append_crc16_checksum(frame.data(), frame.size());
    return frame;
}

inline void receive(uint8_t* bytes, uint32_t size)
{
    uart_rx(uart_port, bytes, size);
}

inline void receive(vt03_frame frame)
{
    receive(frame.data(), frame.size());
}
} // namespace test
