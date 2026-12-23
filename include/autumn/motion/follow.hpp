#pragma once

#include "autumn/motion/motion_common.hpp"
#include "autumn/motion/path.hpp"
#include "autumn/util/asset.hpp"
#include "autumn/util/pose.hpp"
#include "autumn/util/units.hpp"

#include <vector>

namespace autumn {

// follow() is pure pursuit. Boomerang is moveToPose, not a follow mode.
struct FollowParams {
    Number maxLateralSpeed = Number(1.0);
    Number maxAngularSpeed = Number(1.0);
    Length earlyExitRange = 1_in;
};

ParsedPath parsePathAsset(const asset& pathAsset);

void follow(const asset& pathAsset, Length lookahead, Time timeout, bool reversed, FollowParams params,
            MotionSettings settings);

// Pursuit tracker. Closest-point and lookahead walk PlannedPath samples.
// commands are 0–127 values, one per sample.
void followPursuit(const PlannedPath& path, const std::vector<double>& commands, Length lookahead, Time timeout,
                   bool reversed, FollowParams params, MotionSettings settings);

// RAMSETE tracker. Consumes PlannedPath plus one plan; does not replan.
void followPlannedRamsete(const PlannedPath& path, const PathPlan& plan, Time timeout, bool reversed, bool exitAtEnd,
                          MotionSettings settings);

} // namespace autumn
