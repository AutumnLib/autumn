#include "autumn/chassis/tank_drivetrain.hpp"

#include "autumn/control/chassis_speeds.hpp"
#include "autumn/control/velocity_drive.hpp"

#include <algorithm>
#include <cmath>

namespace autumn {

namespace {

std::int32_t toMillivolts(double millivolts) {
    const double clamped = std::clamp(millivolts, -12000.0, 12000.0);
    return static_cast<std::int32_t>(std::lround(clamped));
}

} // namespace

TankDrivetrain::TankDrivetrain(pros::MotorGroup& left, pros::MotorGroup& right, double trackWidthInches,
                               double wheelDiameterInches, double gearRatio, double maxVoltageMv)
    : left_(left),
      right_(right),
      kinematics_(trackWidthInches),
      wheelDiameterIn_(wheelDiameterInches),
      gearRatio_(gearRatio),
      maxVoltageMv_(maxVoltageMv),
      leftVelocityPid_(0.0, 0.0, 0.0, 0.0, false),
      rightVelocityPid_(0.0, 0.0, 0.0, 0.0, false) {}

void TankDrivetrain::setMaxVoltage(double maxVoltageMv) { maxVoltageMv_ = maxVoltageMv; }

void TankDrivetrain::setVelocityGains(PID leftPid, PID rightPid, Feedforward feedforward) {
    leftVelocityPid_ = leftPid;
    rightVelocityPid_ = rightPid;
    feedforward_ = feedforward;
    velocityLoopConfigured_ = true;
}

void TankDrivetrain::setBrakeMode(pros::motor_brake_mode_e_t mode) {
    left_.set_brake_mode_all(mode);
    right_.set_brake_mode_all(mode);
}

void TankDrivetrain::stop() {
    left_.move_voltage(0);
    right_.move_voltage(0);
}

void TankDrivetrain::setVoltage(const ChassisVoltageCommand& command) {
    (void)command.strafeMv;
    double leftMv = command.forwardMv + command.turnMv;
    double rightMv = command.forwardMv - command.turnMv;
    const double peak =
        std::max({std::abs(leftMv), std::abs(rightMv), 1e-6});
    const double limit = std::max(maxVoltageMv_, 1e-6);
    if (peak > limit) {
        const double scale = limit / peak;
        leftMv *= scale;
        rightMv *= scale;
    }
    applyWheelMillivolts(leftMv, rightMv);
}

void TankDrivetrain::setVelocity(const ChassisVelocityCommand& command) {
    (void)command.vyIps;
    const WheelSpeeds wheelTargets = kinematics_.toWheelSpeeds(ChassisSpeeds{
        command.vxIps,
        0.0,
        command.omegaRadps,
    });

    const double halfTrack = kinematics_.trackWidthInches() / 2.0;
    const double leftAccel = command.axIps2 - command.alphaRadps2 * halfTrack;
    const double rightAccel = command.axIps2 + command.alphaRadps2 * halfTrack;

    const double leftMeasured = readWheelSpeedIps(left_, wheelDiameterIn_, gearRatio_);
    const double rightMeasured = readWheelSpeedIps(right_, wheelDiameterIn_, gearRatio_);
    const double limit = std::max(maxVoltageMv_, 1e-6);

    if (!velocityLoopConfigured_) {
        applyWheelMillivolts(0.0, 0.0);
        return;
    }

    const double leftMv = std::clamp(
        feedforward_.calculate(wheelTargets.left, leftAccel) +
            leftVelocityPid_.update(wheelTargets.left - leftMeasured),
        -limit, limit);
    const double rightMv = std::clamp(
        feedforward_.calculate(wheelTargets.right, rightAccel) +
            rightVelocityPid_.update(wheelTargets.right - rightMeasured),
        -limit, limit);

    applyWheelMillivolts(leftMv, rightMv);
}

void TankDrivetrain::applyWheelMillivolts(double leftMv, double rightMv) {
    left_.move_voltage(toMillivolts(leftMv));
    right_.move_voltage(toMillivolts(rightMv));
}

} // namespace autumn