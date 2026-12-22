#pragma once

#include "autumn/chassis/drivetrain_commands.hpp"

#include "pros/motor_group.hpp"

namespace autumn {

class IDrivetrain {
public:
    virtual void setBrakeMode(pros::motor_brake_mode_e_t mode) = 0;
    virtual void stop() = 0;
    virtual void setVoltage(const ChassisVoltageCommand& command) = 0;
    virtual void setVelocity(const ChassisVelocityCommand& command) = 0;
    virtual ~IDrivetrain() = default;
};

} // namespace autumn