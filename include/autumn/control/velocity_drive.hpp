#pragma once

#include "autumn/control/feedforward.hpp"
#include "autumn/control/pid.hpp"
#include "autumn/control/chassis_speeds.hpp"
#include "autumn/control/differential_drive_kinematics.hpp"
#include "autumn/motion/motion_common.hpp"

#include "pros/motor_group.hpp"

namespace autumn {

// PROS reports cartridge RPM; wheel linear speed uses wheel travel per motor revolution.
double wheelSpeedIpsFromMotorRpm(double motorRpm, double wheelDiameterIn, double gearRatio = 1.0);
double motorRpmFromWheelSpeedIps(double wheelSpeedIps, double wheelDiameterIn, double gearRatio = 1.0);

double readWheelSpeedIps(const pros::MotorGroup& motor, double wheelDiameterIn, double gearRatio = 1.0);

void driveVelocity(pros::MotorGroup& left, pros::MotorGroup& right, const WheelSpeeds& targetIps,
                   PID& leftVelocityPid, PID& rightVelocityPid, Feedforward& feedforward, double wheelDiameterIn,
                   double gearRatio = 1.0, double maxVoltage = 127.0);

void resetWheelSpeedEstimates(pros::MotorGroup& left, pros::MotorGroup& right, double wheelDiameterIn,
                              double gearRatio = 1.0);

void driveWheelSpeeds(pros::MotorGroup& left, pros::MotorGroup& right, double leftSpeedIps, double rightSpeedIps,
                      double leftAccelIps2, double rightAccelIps2, const MotionSettings& settings);

} // namespace autumn
