#include <pidpendulum/motor_backend.hpp>

#include <rc/motor.h>

namespace pidpendulum {

int LibrobotcontrolMotorApi::initialize() noexcept { return rc_motor_init(); }
int LibrobotcontrolMotorApi::cleanup() noexcept { return rc_motor_cleanup(); }
int LibrobotcontrolMotorApi::set_standby(const int enabled) noexcept
{
    return rc_motor_standby(enabled);
}
int LibrobotcontrolMotorApi::set_duty(const int channel,
                                     const double duty) noexcept
{
    return rc_motor_set(channel, duty);
}
int LibrobotcontrolMotorApi::free_spin(const int channel) noexcept
{
    return rc_motor_free_spin(channel);
}
int LibrobotcontrolMotorApi::brake(const int channel) noexcept
{
    return rc_motor_brake(channel);
}

} // namespace pidpendulum
