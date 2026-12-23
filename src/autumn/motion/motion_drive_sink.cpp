#include "autumn/motion/motion_drive_sink.hpp"

#include "autumn/chassis/drivetrain_commands.hpp"
#include "autumn/chassis/idrivetrain.hpp"

#include <algorithm>
#include <cmath>

namespace autumn {

void driveScaledDrivetrain(IDrivetrain& drivetrain, double lateral, double angular, double maxVoltage) {
    const double scale = std::max(std::abs(maxVoltage), 1e-6);
    double leftOut = lateral + angular;
    double rightOut = lateral - angular;
    const double peak = std::max(std::abs(leftOut), std::abs(rightOut));
    if (peak > scale) {
        leftOut *= scale / peak;
        rightOut *= scale / peak;
    }
    driveWheelMillivoltsDrivetrain(drivetrain, leftOut / scale * 12000.0, rightOut / scale * 12000.0);
}

void driveWheelMillivoltsDrivetrain(IDrivetrain& drivetrain, double leftMv, double rightMv) {
    drivetrain.setVoltage(ChassisVoltageCommand{
        (leftMv + rightMv) / 2.0,
        0.0,
        (leftMv - rightMv) / 2.0,
    });
}

void driveWheelSpeedsDrivetrain(const MotionSettings& settings, double leftSpeedIps, double rightSpeedIps,
                                double leftAccelIps2, double rightAccelIps2) {
    if (settings.drivetrain == nullptr) {
        return;
    }
    const double track = std::max(to_inches(settings.trackWidth), 1e-6);
    const double vx = (leftSpeedIps + rightSpeedIps) * 0.5;
    const double omega = (rightSpeedIps - leftSpeedIps) / track;
    const double ax = (leftAccelIps2 + rightAccelIps2) * 0.5;
    const double alpha = (rightAccelIps2 - leftAccelIps2) / track;
    settings.drivetrain->setVelocity(ChassisVelocityCommand{vx, 0.0, omega, ax, alpha});
}

void stopMotionDrivetrain(const MotionSettings& settings) {
    if (settings.drivetrain != nullptr) {
        settings.drivetrain->stop();
    }
}

} // namespace autumn