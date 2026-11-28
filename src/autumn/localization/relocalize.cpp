#include "autumn/localization/relocalize.hpp"

#include "autumn/localization/mcl.hpp"

#include <algorithm>
#include <cmath>

namespace autumn::localization {
namespace {

float rayToWall(float sx, float sy, float dirX, float dirY, const FieldConfig& field) {
    float tMin = 1e9f;
    const float eps = 1e-6f;
    if (std::fabs(dirX) > eps) {
        for (float wallX : {field.minX, field.maxX}) {
            const float t = (wallX - sx) / dirX;
            if (t <= 0.0f) {
                continue;
            }
            const float y = sy + t * dirY;
            if (y >= field.minY && y <= field.maxY) {
                tMin = std::min(tMin, t);
            }
        }
    }
    if (std::fabs(dirY) > eps) {
        for (float wallY : {field.minY, field.maxY}) {
            const float t = (wallY - sy) / dirY;
            if (t <= 0.0f) {
                continue;
            }
            const float x = sx + t * dirX;
            if (x >= field.minX && x <= field.maxX) {
                tMin = std::min(tMin, t);
            }
        }
    }
    return tMin < 1e8f ? tMin : -1.0f;
}

} // namespace

std::optional<RelocalizeResult> solveDirectWallPose(const FieldConfig& field, const LocPose& seed,
                                                    const std::array<SensorConfig, 4>& sensors) {
    int used = 0;
    float bestScore = 1e9f;
    LocPose best = seed;

    for (std::size_t i = 0; i < sensors.size(); ++i) {
        const SensorConfig& s = sensors[i];
        if (s.sensor == nullptr) {
            continue;
        }
        const std::int32_t distMm = s.sensor->get_distance();
        if (distMm <= 0 || distMm == PROS_ERR) {
            continue;
        }
        const float measured = static_cast<float>(distMm) / 25.4f;
        const float sinT = std::sin(seed.theta);
        const float cosT = std::cos(seed.theta);
        const float sx = seed.x + s.dx * cosT + s.dy * sinT;
        const float sy = seed.y - s.dx * sinT + s.dy * cosT;
        const float heading = wrapRad(seed.theta + s.dtheta);
        const float dirX = std::sin(heading);
        const float dirY = std::cos(heading);
        const float expected = rayToWall(sx, sy, dirX, dirY, field);
        if (expected <= 0.0f) {
            continue;
        }
        const float residual = std::fabs(expected - measured);
        if (residual < bestScore) {
            bestScore = residual;
            const float along = measured;
            best.x = sx + dirX * along;
            best.y = sy + dirY * along;
            best.theta = seed.theta;
        }
        ++used;
    }

    if (used < 2 || bestScore > 6.0f) {
        return std::nullopt;
    }
    RelocalizeResult out{};
    out.pose = best;
    out.score = bestScore;
    out.valid = true;
    return out;
}

std::optional<Pose> plannedBeamReset(const FieldConfig& field, Pose odomPose, Length expectedRange, int wallAxis,
                                     bool alongX) {
    const double expected = to_inches(expectedRange);
    const double x = to_inches(odomPose.x);
    const double y = to_inches(odomPose.y);
    Pose corrected = odomPose;
    if (alongX) {
        const double wall = wallAxis > 0 ? field.maxX : field.minX;
        corrected.x = inches(wall - wallAxis * expected);
        if (std::fabs(x - to_inches(corrected.x)) > 8.0) {
            return std::nullopt;
        }
    } else {
        const double wall = wallAxis > 0 ? field.maxY : field.minY;
        corrected.y = inches(wall - wallAxis * expected);
        if (std::fabs(y - to_inches(corrected.y)) > 8.0) {
            return std::nullopt;
        }
    }
    (void)field;
    return corrected;
}

} // namespace autumn::localization