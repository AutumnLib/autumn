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

/** Analytic wall intersection from enabled distance sensors (start-of-auton reset). */
std::optional<RelocalizeResult> solveDirectWallPose(const FieldConfig& field, const LocPose& seed,
                                                    const std::array<SensorConfig, 4>& sensors);

/**
 * Planned reset: assume the robot drove into a known wall axis and agrees with a distance read.
 * @param wallAxis +1 for max field edge along X/Y, -1 for min edge
 */
std::optional<Pose> plannedBeamReset(const FieldConfig& field, Pose odomPose, Length expectedRange,
                                     int wallAxis, bool alongX);

} // namespace autumn::localization