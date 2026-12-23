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

// Independent geometry and tracker for followPath(). Default follow() ignores these.
enum class PathGeometry { Polyline, CatmullRom };
enum class PathTracker { Pursuit, Ramsete };

struct PathFollowParams {
    PathGeometry geometry = PathGeometry::Polyline;
    PathTracker tracker = PathTracker::Pursuit;
    Length lookahead = 12_in;
    double maxSpeedIps = 0.0;
    double maxLateralAccelIps2 = 120.0;
    bool exitAtEnd = true;
};

ParsedPath parsePathAsset(const asset& pathAsset);

void follow(const asset& pathAsset, Length lookahead, Time timeout, bool reversed, FollowParams params,
            MotionSettings settings);

// Pursuit tracker. Closest-point and lookahead walk PlannedPath samples.
// commands are 0–127 values, one per sample.
void followPursuit(const PlannedPath& path, const std::vector<double>& commands, Length lookahead, Time timeout,
                   bool reversed, FollowParams params, MotionSettings settings);

// Heading-error speed scale for planned pursuit. RAMSETE already scales with cos(errorTheta).
double pursuitHeadingSpeedScale(double headingErrorDeg);

// Planned pursuit tracker. Consumes PlannedPath plus one plan; does not replan.
void followPlannedPursuit(const PlannedPath& path, const PathPlan& plan, Length lookahead, Time timeout, bool reversed,
                          bool exitAtEnd, MotionSettings settings);

// RAMSETE tracker. Consumes PlannedPath plus one plan; does not replan.
void followPlannedRamsete(const PlannedPath& path, const PathPlan& plan, Time timeout, bool reversed, bool exitAtEnd,
                          MotionSettings settings);

// Named path choices: parse, resample, plan once, then track. Column 3 is a 0–127 cap.
void followPath(const asset& pathAsset, Time timeout, bool reversed, PathFollowParams params, MotionSettings settings);

} // namespace autumn
