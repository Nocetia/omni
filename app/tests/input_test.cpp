#include "control/control.hpp"
#include "configs/build_config.hpp"
#include "configs/robot_config.hpp"
#include "Service/vision.hpp"
#include "referee.hpp"
#include "bsp_usb.hpp"
#include "main.h"
#include "vt03_test.hpp"

#include <cstdio>
#include <cstdlib>
#include <cmath>

extern void input_thread_entry(ULONG);
extern void referee_shoot_received(const referee::sample<ShootData_t>& sample);

namespace
{
using namespace robot;
using pnxtypes::status;

unsigned checks = 0;
unsigned failures = 0;
unsigned cycle = 0;
unsigned startup_cycle = 0;
unsigned recovery_cycle = 0;
bool recovering = false;
uint32_t remote_received_ms = 0;
uint32_t now_ms = 100;
referee::state link{};
template <typename T> referee::sample<T> packet{};
template <typename T> bool available = false;

msg::subscriber<gimbal_input> gimbal_source;
msg::subscriber<chassis_input> chassis_source;
msg::subscriber<vision::telemetry_sample> telemetry_source;
remote::input remote_input{};
imu::attitude::state attitude{};

struct finished
{
};

void check(bool condition, const char* description)
{
    ++checks;
    if (!condition)
    {
        ++failures;
        std::fprintf(stderr, "FAIL: %s\n", description);
    }
}

template <typename T> bool read_packet(referee::sample<T>& destination)
{
    if (available<T>)
    {
        destination = packet<T>;
    }
    return available<T>;
}

void publish_remote_frame()
{
    test::receive(test::encode_vt03(remote_input.value));
}

#if KEYBOARD_CONTROL
// Exercise the real TaskInput coordinator with continuous, multi-turn yaw feedback.
constexpr float front_position = math::two_pi + cfg::chassis.yaw_front;
constexpr float rear_position = math::two_pi + cfg::chassis.yaw_rear;
constexpr float start_yaw = 2.0f * math::two_pi + 1.0f;

void publish_yaw(float position, float velocity, float world_yaw)
{
    gimbal_sample motors{};
    motors.received_ms = now_ms + 1;
    motors.gimbal.yaw.state = motor::state::online;
    motors.gimbal.pitch.state = motor::state::online;
    motors.gimbal.yaw.fdb.position = position;
    motors.gimbal.yaw.fdb.velocity = velocity;
    gimbal_feedback.publish(motors);
    attitude.total_yaw = world_yaw;
}

bool near(float actual, float expected)
{
    return std::isfinite(actual) && std::abs(actual - expected) < 0.0001f;
}
#endif

void next_cycle()
{
    gimbal_input gimbal{};
    chassis_input chassis{};
    vision::telemetry_sample telemetry{};
    check(gimbal_source.read(gimbal) == status::ok, "Input publishes complete gimbal input");
    check(chassis_source.read(chassis) == status::ok, "Input publishes complete chassis input");

    if (startup_cycle == 0)
    {
        check(test::uart_starts == 1 && !test::uart_rx.valid() && !gimbal.remote.armed,
            "An initial UART RX startup failure leaves Input running and disarmed");
        ++startup_cycle;
        now_ms += cfg::remote_retry_ms - 1;
        return;
    }
    if (startup_cycle == 1)
    {
        check(test::uart_starts == 1,
            "Input waits for the configured interval before retrying failed RX startup");
        ++startup_cycle;
        ++now_ms;
        return;
    }
    if (startup_cycle == 2)
    {
        check(test::uart_starts == 2 && test::uart_stops == 1 && test::uart_rx.valid(),
            "Failed UART startup is stopped and retried successfully at the retry interval");
        ++startup_cycle;
    }

    if (recovering)
    {
        switch (recovery_cycle++)
        {
            case 0:
            {
                now_ms += 1000;
                return;
            }
            case 1:
            {
                check(!gimbal.remote.armed && !chassis.remote.armed,
                    "A long period without actual VT03 frames disarms both control chains");
                remote_input.value.pause = true;
                publish_remote_frame();
                break;
            }
            case 2:
            {
                check(!gimbal.remote.armed && !chassis.remote.armed,
                    "A reconnecting VT03 with pause held only establishes the edge baseline");
                publish_remote_frame();
                break;
            }
            case 3:
            {
                check(!gimbal.remote.armed && test::uart_starts == 2 && test::uart_stops == 1,
                    "Holding pause across fresh frames does not arm or restart healthy UART");
                remote_input.value.pause = false;
                publish_remote_frame();
                break;
            }
            case 4:
            {
                remote_input.value.pause = true;
                publish_remote_frame();
                break;
            }
            case 5:
            {
                check(gimbal.remote.armed && chassis.remote.armed,
                    "A new pause press after reconnect arms both chains normally");
                test::uart_status = status::error;
                break;
            }
            case 6:
            {
                check(!gimbal.remote.armed && !chassis.remote.armed &&
                          test::uart_stops == 2 && test::uart_starts == 3 &&
                          test::uart_rx.valid(),
                    "A real UART RX error disarms Input and restarts reception");
                publish_remote_frame();
                break;
            }
            case 7:
            {
                check(!gimbal.remote.armed,
                    "The first frame after UART recovery cannot reuse a held pause edge");
                remote_input.value.pause = false;
                publish_remote_frame();
                break;
            }
            case 8:
            {
                remote_input.value.pause = true;
                publish_remote_frame();
                break;
            }
            case 9:
            {
                check(gimbal.remote.armed && chassis.remote.armed,
                    "UART recovery accepts a new pause edge and resumes normal control input");
                throw finished{};
            }
        }
        ++now_ms;
        return;
    }

    switch (cycle++)
    {
        case 0:
        {
            check(test::uart_configures == 2 && test::uart_inits == 2 &&
                      test::uart_starts == 2 && test::uart_line.baud_rate == 921600,
                "Input starts the real VT03 receiver at the proven 921600 baud rate");
            check(!gimbal.shooter.heat_valid && !gimbal.vision_feedback.valid,
                "No referee packets means no heat or telemetry feedback");
            check(!gimbal.remote.armed && !chassis.remote.armed,
                "Input starts with both control chains disarmed");
            link.online = true;
            available<GameRobotStatus_t> = true;
            packet<GameRobotStatus_t> = {{}, 20, 4};
            packet<GameRobotStatus_t>.data.robot_id = 3;
            packet<GameRobotStatus_t>.data.shooter_barrel_heat_limit = 200;
            packet<GameRobotStatus_t>.data.shooter_barrel_cooling_value = 40;

            gimbal_sample motors{};
            motors.received_ms = 80;
            motors.gimbal.yaw.state = motor::state::online;
            motors.gimbal.yaw.fdb.position = 1.25f;
            motors.gimbal.yaw.fdb.velocity = -0.5f;
            motors.fric_left.fdb.velocity = 100.0f;
            gimbal_feedback.publish(motors);
            chassis_sample wheels{};
            wheels.received_ms = 75;
            wheels.chassis.wheel_rf.fdb.velocity = 12.0f;
            chassis_feedback.publish(wheels);
            vision::target target{};
            target.received_ms = 90;
            target.sequence = 7;
            target.yaw = 0.5f;
            target.valid = true;
            vision::targets.publish(target);
            publish_remote_frame();
            break;
        }
        case 1:
        {
            check(!gimbal.shooter.heat_valid, "Online link alone cannot supply missing heat");
            check(gimbal.received_ms == 80 && chassis.received_ms == 75 &&
                      gimbal.gimbal.yaw.fdb.position == 1.25f &&
                      gimbal.shooter.fric_left.fdb.velocity == 100.0f &&
                      chassis.chassis.wheel_rf.fdb.velocity == 12.0f,
                "Motor values and source acquisition times reach their control inputs");
            check(chassis.yaw_received_ms == 80 &&
                      chassis.yaw.state == motor::state::online &&
                      chassis.yaw.fdb.position == 1.25f && chassis.yaw.fdb.velocity == -0.5f,
                "Chassis receives yaw feedback with its original gimbal snapshot timestamp");
            check(gimbal.vision.sequence == 7 && gimbal.vision.received_ms == 90 &&
                      gimbal.vision.yaw == 0.5f,
                "Input preserves vision target sequence, timestamp and units");
            available<PowerHeatData_t> = true;
            packet<PowerHeatData_t> = {{}, 30, 8};
            packet<PowerHeatData_t>.data.shoot_id1_17mm_cooling_heat = 25;
            remote_input.value.pause = true;
            publish_remote_frame();
            break;
        }
        case 2:
        {
            check(gimbal.shooter.heat_valid && gimbal.shooter.heat == 25.0f &&
                      gimbal.shooter.heat_limit == 200.0f && gimbal.shooter.cooling_rate == 40.0f &&
                      gimbal.shooter.heat_sequence == 8,
                "Status and heat packets supply the shooter with the heat packet sequence");
            check(gimbal.remote.armed && chassis.remote.armed &&
                      gimbal.remote.session == chassis.remote.session,
                "Remote edge is mapped once and shared by both control chains");
            remote_received_ms = gimbal.remote.received_ms;
            check(remote_received_ms == now_ms &&
                      chassis.remote.received_ms == remote_received_ms,
                "Original receiver frames use their Input processing timestamp");
            check(!gimbal.vision_feedback.valid && !telemetry_source.available(),
                "Telemetry waits for the first measured bullet speed");
            available<ShootData_t> = true;
            packet<ShootData_t> = {{1, 1, 10, 25.0f}, 102, 3};
            referee_shoot_received(packet<ShootData_t>);
            referee_shoot_received(packet<ShootData_t>);
            referee_shoot_received(packet<ShootData_t>);
            const referee::sample<ShootData_t> other{{2, 2, 1, 16.0f}, 102, 4};
            referee_shoot_received(other);
            break;
        }
        case 3:
        {
            check(gimbal.remote.received_ms == remote_received_ms &&
                      chassis.remote.received_ms == remote_received_ms && gimbal.remote.armed,
                "An online cached read neither refreshes frame time nor replays pause");
            check(gimbal.vision_feedback.valid && gimbal.vision_feedback.detect_color &&
                      gimbal.vision_feedback.bullet_count == 3,
                "All own-barrel shot callbacks are counted between two input cycles");
            check(telemetry_source.read(telemetry) == status::ok && telemetry.valid &&
                      telemetry.data.bullet_count == 3 && telemetry.data.bullet_speed == 25.0f &&
                      telemetry.received_ms == attitude.received_ms,
                "Input generates telemetry from referee feedback and source attitude");
            now_ms = 5000;
            break;
        }
        case 4:
        {
            check(gimbal.shooter.heat_valid && gimbal.vision_feedback.valid,
                "An online referee link keeps old packet types usable without per-type timeouts");
            check(gimbal.shooter.heat_sequence == 8 && gimbal.vision_feedback.bullet_count == 3,
                "Repeated reads do not create heat observations or shot events");
            check(gimbal.received_ms == 80 && chassis.received_ms == 75 &&
                      chassis.yaw_received_ms == 80 &&
                      gimbal.vision.received_ms == 90,
                "Repeated aggregation never refreshes source timestamps");
            check(!gimbal.remote.armed && !chassis.remote.armed,
                "Remote timeout remains independent of the referee online state");
            check(test::uart_starts == 2 && test::uart_stops == 1,
                "Ordinary remote silence does not restart a healthy UART receiver");
            link.online = false;
            break;
        }
        case 5:
        {
            check(!gimbal.shooter.heat_valid && !gimbal.vision_feedback.valid,
                "One referee offline state invalidates both heat and telemetry feedback");
            link.online = true;
            packet<GameRobotStatus_t>.data.robot_id = 103;
            ++packet<GameRobotStatus_t>.sequence;
            break;
        }
        case 6:
        {
            check(gimbal.shooter.heat_valid && gimbal.vision_feedback.valid &&
                      !gimbal.vision_feedback.detect_color && gimbal.shooter.heat_sequence == 8,
                "Reconnection restores data; status changes do not invent new heat samples");
            check(gimbal.vision_feedback.bullet_count == 3,
                "Reconnection does not replay previously counted shots");
            packet<GameRobotStatus_t>.data.robot_id = 0;
            break;
        }
        case 7:
        {
            check(!gimbal.vision_feedback.valid, "Unknown robot ID cannot choose a target color");
#if KEYBOARD_CONTROL
            remote_input.value.pause = false;
            publish_remote_frame();
            publish_yaw(front_position + 0.2f, 0.0f, start_yaw);
            break;
#else
            recovering = true;
            break;
#endif
        }
#if KEYBOARD_CONTROL
        case 8:
        {
            check(!gimbal.remote.armed, "Reconnect establishes the pause edge baseline");
            remote_input.value.pause = true;
            publish_remote_frame();
            break;
        }
        case 9:
        {
            check(gimbal.remote.armed, "A new pause press arms the head-turn session");
            remote_input.value.pause = false;
            remote_input.value.key.Q = 1;
            publish_remote_frame();
            break;
        }
        case 10:
        {
            check(chassis.remote.chassis.mode == chassis::mode::decoupled,
                "Spin is active before requesting the head turn");
            remote_input.value.key.Q = 0;
            remote_input.value.key.R = 1;
            publish_remote_frame();
            remote_input.value.key.R = 0;
            publish_remote_frame();
            break;
        }
        case 11:
        {
            check(gimbal.remote.gimbal.mode == gimbal::mode::turn &&
                      near(gimbal.remote.gimbal.yaw_target, start_yaw + math::pi),
                "An R press and release in one RX batch still requests the pi world-yaw turn");
            check(chassis.remote.chassis.head == chassis::head::front &&
                      gimbal.remote.chassis.head == chassis::head::front &&
                      chassis.remote.chassis.mode == chassis::mode::decoupled &&
                      near(chassis.remote.chassis.vx, 0.0f) &&
                      near(chassis.remote.chassis.vy, 0.0f) &&
                      near(chassis.remote.chassis.wz, 0.0f) && !chassis.remote.chassis.ifturn,
                "Input consumes R locally and publishes one consistent stopped turn state");
            // No new remote frame: a cached R must not restart the turn.
            publish_yaw(front_position + 0.5f, 0.0f, start_yaw + 0.35f);
            break;
        }
        case 12:
        {
            check(gimbal.remote.gimbal.mode == gimbal::mode::turn &&
                      near(gimbal.remote.gimbal.yaw_target, start_yaw + math::pi),
                "World target stays fixed despite joint/base motion and a cached R input");
            remote_input.value.key.R = 0;
            publish_remote_frame();
            publish_yaw(rear_position, 0.0f, start_yaw + math::pi - math::two_pi);
            break;
        }
        case 13:
        {
            check(gimbal.remote.gimbal.mode == gimbal::mode::turn &&
                      chassis.remote.chassis.head == chassis::head::front,
                "Rear mechanical zero and a world yaw one revolution away cannot finish the turn");
            publish_yaw(rear_position, 0.0f, start_yaw + math::pi);
            attitude.roll = math::pi / 6.0f;
            attitude.pitch = math::pi / 3.0f;
            attitude.gyro.y = 0.25f;
            attitude.gyro.z = 0.0f;
            break;
        }
        case 14:
        {
            check(gimbal.remote.gimbal.mode == gimbal::mode::turn &&
                      chassis.remote.chassis.head == chassis::head::front,
                "World yaw rate prevents completion despite zero joint speed and gyro Z");
            remote_input.value.key.R = 1;
            publish_remote_frame();
            publish_yaw(rear_position + 0.2f, 1.0f, start_yaw + math::pi - 0.01f);
            attitude.gyro.y = -std::cos(attitude.roll);
            attitude.gyro.z = std::sin(attitude.roll);
            break;
        }
        case 15:
        {
            check(gimbal.remote.gimbal.mode == gimbal::mode::manual &&
                      chassis.remote.chassis.mode == chassis::mode::follow &&
                      chassis.remote.chassis.head == chassis::head::rear &&
                      gimbal.remote.chassis.head == chassis::head::rear,
                "Settled world yaw commits Rear and follow despite joint motion and new R");
            remote_input.value.key.R = 0;
            remote_input.value.key.SHIFT = 1;
            publish_remote_frame();
            break;
        }
        case 16:
        {
            check(chassis.remote.chassis.head == chassis::head::rear &&
                      chassis.remote.chassis.mode == chassis::mode::decoupled,
                "The selected rear head persists across normal input publications");
            remote_input.value.key.R = 1;
            publish_remote_frame();
            break;
        }
        case 17:
        {
            check(gimbal.remote.gimbal.mode == gimbal::mode::turn &&
                      near(gimbal.remote.gimbal.yaw_target, start_yaw - 0.01f) &&
                      chassis.remote.chassis.head == chassis::head::rear,
                "Rear-to-front turn subtracts pi from the new continuous world yaw");
            publish_yaw(front_position + 0.4f, 0.0f, start_yaw - 0.01f);
            break;
        }
        case 18:
        {
            check(gimbal.remote.gimbal.mode == gimbal::mode::manual &&
                      chassis.remote.chassis.head == chassis::head::front &&
                      chassis.remote.chassis.mode == chassis::mode::decoupled,
                "Returning to Front retains decoupled mode while SHIFT remains held");
            remote_input.value.key.R = 0;
            remote_input.value.key.SHIFT = 0;
            publish_remote_frame();
            break;
        }
        case 19:
        {
            check(chassis.remote.chassis.head == chassis::head::front &&
                      chassis.remote.chassis.mode == chassis::mode::follow,
                "Releasing SHIFT after the turn restores follow with the selected head");
            remote_input.value.key.R = 1;
            publish_remote_frame();
            break;
        }
        case 20:
        {
            check(gimbal.remote.gimbal.mode == gimbal::mode::turn,
                "A later R press can start another turn");
            remote_input.value.key.R = 0;
            remote_input.value.pause = true;
            publish_remote_frame();
            break;
        }
        case 21:
        {
            check(!gimbal.remote.armed && !chassis.remote.armed &&
                      chassis.remote.chassis.head == chassis::head::front,
                "Disarming cancels a pending turn without committing its target head");
            remote_input.value.pause = false;
            publish_remote_frame();
            break;
        }
        case 22:
        {
            remote_input.value.pause = true;
            publish_remote_frame();
            break;
        }
        case 23:
        {
            check(gimbal.remote.armed && gimbal.remote.gimbal.mode == gimbal::mode::manual &&
                      chassis.remote.chassis.head == chassis::head::front,
                "Rearming does not replay an interrupted head turn");
            recovering = true;
            break;
        }
#endif
        default:
        {
            throw finished{};
        }
    }
    ++now_ms;
    attitude.online = true;
    attitude.stage = imu::attitude::phase::running;
    attitude.received_ms = now_ms;
    ++attitude.sequence;
    imu::attitude::output.publish(attitude);
}
} // namespace

namespace referee
{
template <> bool read(sample<GameRobotStatus_t>& value)
{
    return read_packet(value);
}

template <> bool read(sample<PowerHeatData_t>& value)
{
    return read_packet(value);
}

template <> bool read(sample<ShootData_t>& value)
{
    return read_packet(value);
}

state read()
{
    return link;
}
} // namespace referee

// Deterministic single-thread runtime for the real TaskInput loop and msg copies.
// Does not emulate ThreadX scheduling, mutex contention or the referee UART parser.
extern "C" uint32_t HAL_GetTick()
{
    return now_ms;
}

extern "C" UINT _tx_mutex_create(TX_MUTEX*, CHAR*, UINT)
{
    return TX_SUCCESS;
}

extern "C" UINT _tx_mutex_get(TX_MUTEX*, ULONG)
{
    return TX_SUCCESS;
}

extern "C" UINT _tx_mutex_put(TX_MUTEX*)
{
    return TX_SUCCESS;
}

extern "C" UINT _tx_thread_sleep(ULONG)
{
    next_cycle();
    return TX_SUCCESS;
}

namespace bsp::usb
{
pnxtypes::status on_rx(rx_callback) noexcept
{
    std::abort();
}

bool connected() noexcept
{
    std::abort();
}

pnxtypes::status write(const uint8_t*, uint32_t, uint32_t&, uint32_t) noexcept
{
    std::abort();
}
} // namespace bsp::usb

int main()
{
    test::uart_failed_starts = 1;
    gimbal_feedback.init();
    chassis_feedback.init();
    gimbal_inputs.init();
    chassis_inputs.init();
    imu::attitude::output.init();
    vision::targets.init();
    vision::telemetry.init();
    gimbal_source = gimbal_inputs.subscribe();
    chassis_source = chassis_inputs.subscribe();
    telemetry_source = vision::telemetry.subscribe();
    try
    {
        input_thread_entry(0);
        check(false, "Input task must reach all test cycles");
    }
    catch (const finished&)
    {
    }
    std::printf("Input tests: %u checks, %u failures\n", checks, failures);
    return failures == 0 ? 0 : 1;
}
