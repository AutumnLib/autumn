#include "autumn/control/velocity_drive.hpp"

#include "autumn/motion/motion_common.hpp"

#include <algorithm>
#include <cmath>

namespace autumn {

namespace {

double filteredLeftIps = 0.0;
double filteredRightIps = 0.0;

double wheelCircumferenceIn(double wheelDiameterIn, double gearRatio) {
    return std::max(gearRatio, 0.0) * M_PI * std::max(wheelDiameterIn, 0.0);
}

} // namespace

double wheelSpeedIpsFromMotorRpm(double motorRpm, double wheelDiameterIn, double gearRatio) {
    return (motorRpm / 60.0) * wheelCircumferenceIn(wheelDiameterIn, gearRatio);
}

double motorRpmFromWheelSpeedIps(double wheelSpeedIps, double wheelDiameterIn, double gearRatio) {
    const double circumference = wheelCircumferenceIn(wheelDiameterIn, gearRatio);
    if (circumference < 1e-9) {
        return 0.0;
    }
    return wheelSpeedIps * 60.0 / circumference;
}

double readWheelSpeedIps(const pros::MotorGroup& motor, double wheelDiameterIn, double gearRatio) {
    return wheelSpeedIpsFromMotorRpm(motor.get_actual_velocity(), wheelDiameterIn, gearRatio);
}

void resetWheelSpeedEstimates(pros::MotorGroup& left, pros::MotorGroup& right, double wheelDiameterIn,
                              double gearRatio) {
    filteredLeftIps = readWheelSpeedIps(left, wheelDiameterIn, gearRatio);
    filteredRightIps = readWheelSpeedIps(right, wheelDiameterIn, gearRatio);
}

void driveWheelSpeeds(pros::MotorGroup& left, pros::MotorGroup& right, double leftSpeedIps, double rightSpeedIps,
                      double leftAccelIps2, double rightAccelIps2, const MotionSettings& settings) {
    const double wheelDiameterIn = to_inches(settings.wheelDiameter);
    const double gearRatio = settings.driveGearRatio;

    const double leftMeasured = readWheelSpeedIps(left, wheelDiameterIn, gearRatio);
    const double rightMeasured = readWheelSpeedIps(right, wheelDiameterIn, gearRatio);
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
                   PID& leftVelocityPid, PID& rightVelocityPid, Feedforward& feedforward, double wheelDiameterIn,
                   double gearRatio, double maxVoltage) {
    const double leftMeasured = readWheelSpeedIps(left, wheelDiameterIn, gearRatio);
    const double rightMeasured = readWheelSpeedIps(right, wheelDiameterIn, gearRatio);

    const double leftOut = std::clamp(
        feedforward.calculate(targetIps.left, 0.0) + leftVelocityPid.update(targetIps.left - leftMeasured), -maxVoltage,
        maxVoltage);
    const double rightOut = std::clamp(
        feedforward.calculate(targetIps.right, 0.0) + rightVelocityPid.update(targetIps.right - rightMeasured),
        -maxVoltage, maxVoltage);

    tankDrive(left, right, leftOut, rightOut);
}

} // namespace autumn