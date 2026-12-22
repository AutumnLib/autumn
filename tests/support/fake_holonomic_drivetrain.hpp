#pragma once

#include "autumn/chassis/idrivetrain.hpp"

namespace autumn::test {

class FakeHolonomicDrivetrain : public IDrivetrain {
public:
    void setBrakeMode(pros::motor_brake_mode_e_t mode) override { lastBrakeMode_ = mode; }

    void stop() override { stopped_ = true; }

    void setVoltage(const ChassisVoltageCommand& command) override { lastVoltage_ = command; }

    void setVelocity(const ChassisVelocityCommand& command) override {
        stopped_ = false;
        lastVelocity_ = command;
    }

    const ChassisVelocityCommand& lastVelocity() const { return lastVelocity_; }
    const ChassisVoltageCommand& lastVoltage() const { return lastVoltage_; }
    bool stopped() const { return stopped_; }
    pros::motor_brake_mode_e_t lastBrakeMode() const { return lastBrakeMode_; }

private:
    ChassisVelocityCommand lastVelocity_{};
    ChassisVoltageCommand lastVoltage_{};
    pros::motor_brake_mode_e_t lastBrakeMode_{};
    bool stopped_ = false;
};

} // namespace autumn::test