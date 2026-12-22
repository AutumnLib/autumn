#pragma once

#include "autumn/localization/localization_config.hpp"
#include "autumn/util/pose.hpp"

#include <optional>

namespace autumn::localization {

struct RelocalizeResult {
    LocPose pose{};
    float score = 0.0f;
    bool valid = false;
};

/** RW `distanceResetPosition` gate thresholds (inches / radians unless noted). */
struct DistanceResetGates {
    double maxOdomMismatchIn = 8.0;
    double maxRangeMismatchIn = 3.0;
    double maxAbsHeadingRad = 0.44; // ~25 deg
};

/** Analytic wall intersection from enabled distance sensors (start-of-auton reset). */
std::optional<RelocalizeResult> solveDirectWallPose(const FieldConfig& field, const LocPose& seed,
                                                    const std::array<SensorConfig, 4>& sensors);

/**
 * Planned reset: assume the robot drove into a known wall axis and agrees with a distance read.
 * @param wallAxis +1 for max field edge along X/Y, -1 for min edge
 */
std::optional<Pose> plannedBeamReset(const FieldConfig& field, Pose odomPose, Length expectedRange,
                                     int wallAxis, bool alongX);

/**
 * Snap one wall axis using a live distance read, rejecting when the reading disagrees with the
 * planned nominal range or odom disagrees with the corrected pose beyond gated limits.
 */
std::optional<Pose> distanceResetPosition(const FieldConfig& field, Pose odomPose, Length measuredRange,
                                          Length nominalRange, int wallAxis, bool alongX,
                                          DistanceResetGates gates = {});

} // namespace autumn::localization