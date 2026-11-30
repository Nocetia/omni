#pragma once

#include "config.hpp"
#include "status.hpp"

// user_config.hpp includes PS2 declarations, but Input's VT03 path never accesses GPIO.
// Keep real board configuration types without pulling ARM register definitions into host tests.
namespace bsp::gpio
{
pnxtypes::status read(const config&, bool&) noexcept;
pnxtypes::status is_active(const config&, bool&) noexcept;
pnxtypes::status write(const config&, bool) noexcept;
pnxtypes::status set_active(const config&, bool) noexcept;
pnxtypes::status toggle(const config&) noexcept;
} // namespace bsp::gpio
