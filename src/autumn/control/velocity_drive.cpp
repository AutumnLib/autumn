#include "autumn/control/velocity_drive.hpp"

#include "autumn/motion/motion_common.hpp"

#include <algorithm>
#include <cmath>

namespace autumn {

namespace {

double filteredLeftIps = 0.0;
double filteredRightIps = 0.0;

double readWheelSpeedIps(const pros::MotorGroup& motor) {
    return motor.get_actual_velocity();
}

} // namespace

void resetWheelSpeedEstimates(pros::MotorGroup& left, pros::MotorGroup& right) {
    filteredLeftIps = readWheelSpeedIps(left);
    filteredRightIps = readWheelSpeedIps(right);
}

void driveWheelSpeeds(pros::MotorGroup& left, pros::MotorGroup& right, double leftSpeedIps, double rightSpeedIps,
                      double leftAccelIps2, double rightAccelIps2, const MotionSettings& settings) {
    const double leftMeasured = readWheelSpeedIps(left);
    const double rightMeasured = readWheelSpeedIps(right);
    filteredLeftIps = 0.6 * filteredLeftIps + 0.4 * leftMeasured;
    filteredRightIps = 0.6 * filteredRightIps + 0.4 * rightMeasured;

    Feedforward& feedforward = *settings.driveFeedforward;
    PID& leftVelocityPid = *settings.leftVelocityPid;
    PID& rightVelocityPid = *settings.rightVelocityPid;
    const double limit = settings.maxVoltage;

    double leftMv =
        feedforward.calculate(leftSpeedIps, leftAccelIps2) +
        leftVelocityPid.update(leftSpeedIps - filteredLeftIps);
    double rightMv =
        feedforward.calculate(rightSpeedIps, rightAccelIps2) +
        rightVelocityPid.update(rightSpeedIps - filteredRightIps);

    const double peak = std::max({std::abs(leftMv), std::abs(rightMv), 1e-6});
    if (peak > limit) {
        const double scale = limit / peak;
        leftMv *= scale;
        rightMv *= scale;
    }

    tankDrive(left, right, leftMv, rightMv);
}

void driveVelocity(pros::MotorGroup& left, pros::MotorGroup& right, const WheelSpeeds& targetIps,
                   PID& leftVelocityPid, PID& rightVelocityPid, Feedforward& feedforward, double maxVoltage) {
    const double leftMeasured = left.get_actual_velocity();
    const double rightMeasured = right.get_actual_velocity();

    const double leftOut = std::clamp(
        feedforward.calculate(targetIps.left, 0.0) + leftVelocityPid.update(targetIps.left - leftMeasured), -maxVoltage,
        maxVoltage);
    const double rightOut = std::clamp(
        feedforward.calculate(targetIps.right, 0.0) + rightVelocityPid.update(targetIps.right - rightMeasured),
        -maxVoltage, maxVoltage);

    tankDrive(left, right, leftOut, rightOut);
}

} // namespace autumn