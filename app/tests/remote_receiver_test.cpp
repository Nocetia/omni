#include "remoter_receiver.hpp"
#include "vt03_test.hpp"

#include <array>
#include <cstdio>
#include <cstring>
#include <optional>

namespace
{
unsigned checks = 0;
unsigned failures = 0;
unsigned frames = 0;
bool decode_outside_critical = true;
std::array<remotes::reading, 64> decoded_frames{};
constexpr uint32_t timeout_ms = 100;

void check(bool condition, const char* description)
{
    ++checks;
    if (!condition)
    {
        ++failures;
        std::fprintf(stderr, "FAIL: %s\n", description);
    }
}

// Use the original receiver's Decode parameter, just like TaskInput's app adapter.
pnxtypes::status decode(const uint8_t* bytes, uint16_t size, remotes::reading& value)
{
    decode_outside_critical = decode_outside_critical &&
                              test::interrupt_posture == TX_INT_ENABLE;
    const auto result = remotes::vt03::decode(bytes, size, value);
    if (result == pnxtypes::status::ok && remotes::enabled())
    {
        decoded_frames.at(frames++) = value;
    }
    return result;
}
using receiver_type = remotes::receiver<remotes::vt03::frame_size, decode>;
} // namespace

int main()
{
    std::optional<receiver_type> receiver;
    memory::buffer<64> dma;
    const bsp::usart::config port{};
    const bsp::usart::line_config line{921600, bsp::usart::word_length::bits_8,
        bsp::usart::stop_bits::one, bsp::usart::parity::none, false, true};
    check(receiver.emplace().start(port, line, dma) == pnxtypes::status::ok &&
              test::uart_rx.valid(),
        "Receiver configures UART and installs its real RX callback");
    check(test::uart_configures == 1 && test::uart_inits == 1 && test::uart_starts == 1 &&
              test::uart_line.baud_rate == 921600,
        "Receiver uses the supplied UART configuration exactly once");

    remotes::reading controls{};
    controls.left_sw = remotes::sw_state::mid;
    controls.right_x = 1.0f;
    controls.right_y = -1.0f;
    controls.left_x = 0.5f;
    controls.left_y = -0.5f;
    controls.wheel = 1.0f;
    controls.mouse_x = 123;
    controls.mouse_y = -45;
    controls.mouse_left = true;
    controls.mouse_right = true;
    controls.pause = true;
    controls.fn_1 = true;
    controls.fn_2 = true;
    controls.button = true;
    controls.key.R = 1;
    controls.key.SHIFT = 1;
    auto frame = test::encode_vt03(controls);
    remotes::reading value{};
    check(!receiver->read(value, 0, timeout_ms) && frames == 0,
        "No UART bytes means offline, with no decoded frame");
    test::receive(frame.data(), 7);
    check(!receiver->read(value, 10, timeout_ms) && frames == 0,
        "A split frame is retained until all bytes arrive");
    test::receive(frame.data() + 7, frame.size() - 7);
    check(receiver->read(value, 80, timeout_ms) && frames == 1,
        "A complete frame becomes online at read processing time");
    check(value.right_x == 1.0f && value.right_y == -1.0f && value.left_x == 0.5f &&
              value.left_y == -0.5f && value.wheel == 1.0f &&
              value.left_sw == remotes::sw_state::mid,
        "Real VT03 decoding preserves channel normalization and physical switch values");
    check(value.mouse_x == 123 && value.mouse_y == -45 && value.mouse_left &&
              value.mouse_right && value.pause && value.fn_1 && value.fn_2 && value.button &&
              value.key.R && value.key.SHIFT,
        "Real VT03 decoding preserves mouse, keyboard and VT03-specific buttons");
    check(receiver->read(value, 81, timeout_ms) && frames == 1 && value.mouse_x == 123,
        "An empty read returns online and cached data without invoking Decode again");
    check(receiver->read(value, 179, timeout_ms) &&
              !receiver->read(value, 180, timeout_ms) && frames == 1,
        "Cached reads do not refresh time; exactly timeout milliseconds is offline");

    controls.mouse_x = 5;
    auto pressed = test::encode_vt03(controls);
    controls.mouse_x = 3;
    controls.key.R = 0;
    auto released = test::encode_vt03(controls);
    std::array<uint8_t, 2 * remotes::vt03::frame_size> batch{};
    std::memcpy(batch.data(), pressed.data(), pressed.size());
    std::memcpy(batch.data() + pressed.size(), released.data(), released.size());
    test::receive(batch.data(), batch.size());
    check(receiver->read(value, 181, timeout_ms) && frames == 3 &&
              decoded_frames[1].key.R && decoded_frames[1].mouse_x == 5 &&
              !decoded_frames[2].key.R && decoded_frames[2].mouse_x == 3,
        "One read invokes Decode for each coalesced frame in receive order");
    check(!value.key.R && value.mouse_x == 3,
        "The read output is only the latest frame, not the intermediate pressed frame");
    check(receiver->read(value, 182, timeout_ms) && frames == 3,
        "Reading the coalesced cache cannot replay its key and mouse events");
    test::receive(released);
    test::receive(released);
    check(receiver->read(value, 183, timeout_ms) && frames == 5 &&
              decoded_frames[3].mouse_x == 3 && decoded_frames[4].mouse_x == 3,
        "Identical payloads arriving twice still produce two actual frame events");

    auto corrupt = released;
    corrupt[10] ^= 0x80;
    std::array<uint8_t, 3 + 2 * remotes::vt03::frame_size> noisy{};
    noisy[0] = 0xFE;
    noisy[1] = 0xA9;
    noisy[2] = 0x00;
    std::memcpy(noisy.data() + 3, corrupt.data(), corrupt.size());
    std::memcpy(noisy.data() + 3 + corrupt.size(), released.data(), released.size());
    test::receive(noisy.data(), noisy.size());
    check(receiver->read(value, 184, timeout_ms) && frames == 6 && value.mouse_x == 3,
        "Noise and bad CRC are skipped without inventing valid-frame events");

    bool wrapped_ok = true;
    for (unsigned index = 0; index < 40; ++index)
    {
        controls.mouse_x = static_cast<float>(index);
        test::receive(test::encode_vt03(controls));
        const bool online = receiver->read(value, 185 + index, timeout_ms);
        wrapped_ok = wrapped_ok && online && frames == 7 + index && value.mouse_x == index;
    }
    check(wrapped_ok, "Repeated queue wraparound preserves every actual frame");

    test::receive(released.data(), 8);
    check(receiver->read(value, 225, timeout_ms) && frames == 46,
        "A partial frame does not replace the previous online sample");
    test::receive(released.data() + 8, released.size() - 8);
    check(receiver->read(value, 400, timeout_ms) && frames == 47 && value.mouse_x == 3,
        "Original receiver retains a partial frame across silence without a gap reset");

    std::array<uint8_t, 128> pending{};
    test::receive(pending.data(), pending.size());
    test::receive(released);
    check(receiver->read(value, 401, timeout_ms) && frames == 47 && value.mouse_x == 3,
        "Original overflow discards pending bytes but keeps the last valid cache");
    check(!receiver->read(value, 500, timeout_ms),
        "Overflow does not refresh the cached sample timestamp");
    test::receive(released);
    check(receiver->read(value, 501, timeout_ms) && frames == 48,
        "A fresh post-overflow frame is decoded normally");

    remotes::set_enabled(false);
    test::receive(pressed);
    check(!receiver->read(value, 502, timeout_ms) && frames == 48 && value.mouse_x == 0,
        "Disabled receiver returns offline; app ignores its neutral successful decode");
    remotes::set_enabled(true);
    test::receive(released);
    check(receiver->read(value, 503, timeout_ms) && frames == 49,
        "Re-enabling accepts subsequent actual frames");

    test::receive(pressed.data(), 8);
    receiver->read(value, 504, timeout_ms);
    check(bsp::usart::stop_rx(port.instance) == pnxtypes::status::ok &&
              receiver->start(port, line, dma) == pnxtypes::status::ok &&
              receiver->read(value, 505, timeout_ms) && value.mouse_x == 3,
        "Original start does not reset the previous cached sample");
    test::receive(pressed.data() + 8, pressed.size() - 8);
    check(receiver->read(value, 506, timeout_ms) && frames == 50 && value.mouse_x == 5,
        "Original start also retains a previous partial frame");

    test::receive(released.data(), 8);
    receiver->read(value, 507, timeout_ms);
    check(bsp::usart::stop_rx(port.instance) == pnxtypes::status::ok &&
              receiver.emplace().start(port, line, dma) == pnxtypes::status::ok &&
              !receiver->read(value, 508, timeout_ms),
        "Stopping RX before reconstruction gives the app a clean receiver without a heap");
    test::receive(released.data() + 8, released.size() - 8);
    check(!receiver->read(value, 509, timeout_ms) && frames == 50,
        "Reconstruction discards the old partial frame");
    test::receive(released);
    check(receiver->read(value, 510, timeout_ms) && frames == 51,
        "The reconstructed receiver accepts a complete fresh frame");

    bsp::usart::stop_rx(port.instance);
    receiver.emplace().start(port, line, dma);
    test::receive(released.data(), 8);
    check(!receiver->read(value, UINT32_MAX - 5, timeout_ms),
        "A partial frame can begin before the millisecond counter wraps");
    test::receive(released.data() + 8, released.size() - 8);
    check(receiver->read(value, 3, timeout_ms) && frames == 52,
        "A complete frame is decoded after the millisecond counter wraps");
    check(receiver->read(value, 102, timeout_ms) && !receiver->read(value, 103, timeout_ms),
        "Timeout remains strict after the counter wraps");
    test::receive(released);
    receiver->read(value, UINT32_MAX - 5, timeout_ms);
    check(receiver->read(value, 3, timeout_ms) && !receiver->read(value, 94, timeout_ms),
        "Unsigned timestamp subtraction expires a cached frame across counter wrap");
    check(decode_outside_critical && test::interrupt_disables != 0 &&
              test::interrupt_posture == TX_INT_ENABLE,
        "Original read protects its queue, then restores interrupts before all Decode calls");
    bsp::usart::stop_rx(port.instance);

    std::printf("Remote receiver tests: %u checks, %u failures\n", checks, failures);
    return failures == 0 ? 0 : 1;
}
