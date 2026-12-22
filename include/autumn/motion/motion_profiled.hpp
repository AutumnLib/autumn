#pragma once

#include "autumn/motion/motion_common.hpp"
#include "autumn/motion/move_to_point.hpp"
#include "autumn/motion/turn_to.hpp"

namespace autumn {

bool profiledDriveReady(const MotionSettings& settings);

double profileMaxSpeedIps(const MotionSettings& settings, double requestedIps);

void moveToPointProfiled(Pose target, Time timeout, MoveToPointParams params, MotionSettings settings);

void turnProfiled(Angle target, Time timeout, TurnToParams params, MotionSettings settings, SwingSide* lockedSide);

} // namespace autumn