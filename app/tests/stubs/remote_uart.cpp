#include "vt03_test.hpp"

extern "C" UINT _tx_thread_interrupt_control(UINT posture)
{
    const UINT previous = test::interrupt_posture;
    test::interrupt_posture = posture;
    if (posture == TX_INT_DISABLE)
    {
        ++test::interrupt_disables;
    }
    return previous;
}

namespace bsp::usart
{
pnxtypes::status configure(handle instance, const line_config& settings) noexcept
{
    test::uart_port = instance;
    test::uart_line = settings;
    ++test::uart_configures;
    return pnxtypes::status::ok;
}

pnxtypes::status init(const config&, mode) noexcept
{
    ++test::uart_inits;
    return pnxtypes::status::ok;
}

pnxtypes::status start_rx_to_idle(handle instance, uint8_t*, uint32_t, uint32_t,
    rx_callback callback, TX_SEMAPHORE*) noexcept
{
    ++test::uart_starts;
    if (test::uart_failed_starts != 0)
    {
        --test::uart_failed_starts;
        test::uart_rx = {};
        test::uart_status = pnxtypes::status::error;
        return pnxtypes::status::error;
    }
    test::uart_port = instance;
    test::uart_rx = callback;
    test::uart_status = pnxtypes::status::ok;
    return pnxtypes::status::ok;
}

pnxtypes::status rx_status(handle) noexcept
{
    return test::uart_status;
}

pnxtypes::status stop_rx(handle) noexcept
{
    test::uart_rx = {};
    ++test::uart_stops;
    return pnxtypes::status::ok;
}
} // namespace bsp::usart
