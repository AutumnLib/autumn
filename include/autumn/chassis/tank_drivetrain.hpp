#pragma once

#include "autumn/chassis/idrivetrain.hpp"
#include "autumn/control/differential_drive_kinematics.hpp"
#include "autumn/control/feedforward.hpp"
#include "autumn/control/pid.hpp"

#include "pros/motor_group.hpp"

namespace autumn {

class TankDrivetrain : public IDrivetrain {
public:
    TankDrivetrain(pros::MotorGroup& left, pros::MotorGroup& right, double trackWidthInches,
                   double wheelDiameterInches = 4.0, double gearRatio = 1.0, double maxVoltageMv = 12000.0);

    void setMaxVoltage(double maxVoltageMv);

    void setVelocityGains(PID leftPid, PID rightPid, Feedforward feedforward);

    bool velocityLoopConfigured() const { return velocityLoopConfigured_; }

    void setBrakeMode(pros::motor_brake_mode_e_t mode) override;
    void stop() override;
    void setVoltage(const ChassisVoltageCommand& command) override;
    void setVelocity(const ChassisVelocityCommand& command) override;

private:
    void applyWheelMillivolts(double leftMv, double rightMv);

    pros::MotorGroup& left_;
    pros::MotorGroup& right_;
    DifferentialDriveKinematics kinematics_;
    double wheelDiameterIn_;
    double gearRatio_;
    double maxVoltageMv_;
    PID leftVelocityPid_;
    PID rightVelocityPid_;
    Feedforward feedforward_{};
    bool velocityLoopConfigured_ = false;
};

} // namespace autumn