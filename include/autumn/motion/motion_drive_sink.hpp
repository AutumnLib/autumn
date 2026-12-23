#pragma once

#include "autumn/motion/motion_common.hpp"

namespace autumn {

// Mixed lateral/angular commands in maxVoltage units (same convention as driveScaled).
void driveScaledDrivetrain(IDrivetrain& drivetrain, double lateral, double angular, double maxVoltage);

void driveWheelMillivoltsDrivetrain(IDrivetrain& drivetrain, double leftMv, double rightMv);

void driveWheelSpeedsDrivetrain(const MotionSettings& settings, double leftSpeedIps, double rightSpeedIps,
                                double leftAccelIps2, double rightAccelIps2);

void stopMotionDrivetrain(const MotionSettings& settings);

} // namespace autumn