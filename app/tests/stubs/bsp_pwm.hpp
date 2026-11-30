#pragma once

#include "config.hpp"
#include "status.hpp"

// Buzzer configuration is included by user_config.hpp; the VT03 test never drives PWM.
namespace bsp::pwm
{
pnxtypes::status start(handle, channel) noexcept;
pnxtypes::status stop(handle, channel) noexcept;
pnxtypes::status set_duty(handle, channel, float) noexcept;
pnxtypes::status set_period_us(const config&, uint32_t) noexcept;
} // namespace bsp::pwm
