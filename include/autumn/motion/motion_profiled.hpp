#pragma once

#include "autumn/motion/motion_common.hpp"
#include "autumn/motion/move_to_point.hpp"
#include "autumn/motion/move_to_pose.hpp"
#include "autumn/motion/turn_to.hpp"

namespace autumn {

bool profiledDriveReady(const MotionSettings& settings);

/** Logs via reportError and returns false when profiled / velocity output is unavailable. */
bool requireProfiledDrive(const MotionSettings& settings, const char* motionName);

double profileMaxSpeedIps(const MotionSettings& settings, double requestedIps);

void moveToPointProfiled(Pose target, Time timeout, MoveToPointParams params, MotionSettings settings);

// Profiled pose motion. Velocity profile + RAMSETE through IDrivetrain::setVelocity.
// Chassis::moveToPose stays LemLib boomerang and does not call this.
void moveToPoseProfiled(Pose target, Time timeout, MoveToPoseParams params, MotionSettings settings);

void turnProfiled(Angle target, Time timeout, TurnToParams params, MotionSettings settings, SwingSide* lockedSide);

} // namespace autumn