#include "autumn/localization/relocalize.hpp"

#include "autumn/localization/mcl.hpp"
#include "autumn/util/units.hpp"

#include "pros/error.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace autumn::localization {

std::optional<Pose> distanceResetPosition(const FieldConfig& field, Pose odomPose, Length measuredRange,
                                          Length nominalRange, int wallAxis, bool alongX, DistanceResetGates gates);

namespace {

constexpr float kPiOver2 = static_cast<float>(M_PI / 2.0);
constexpr float kWallCornerMargin = 3.0f;
constexpr float kDirectWallPriorWeight = 0.05f;
constexpr float kDirectWallIgnoredSensorPenalty = 2.5f;
constexpr float kDirectWallOutlierPenalty = 4.0f;
constexpr float kRelocalizeOutlierThreshold = 6.0f;
constexpr float kRelocalizeMaxMeanResidual = 5.0f;
constexpr int kRelocalizeMinInlierSensors = 2;
constexpr int kMirrorCheckMinInlierSensors = 3;
constexpr float kAxisClassifyToleranceRad = 30.0f * static_cast<float>(M_PI) / 180.0f;

enum class WallAxisDirection { PosX, NegX, PosY, NegY, Unknown };

struct WallRayHit {
    float distance = -1.0f;
    WallAxisDirection wall = WallAxisDirection::Unknown;
};

struct WallSolveCandidate {
    bool valid = false;
    bool assignmentRejected = false;
    bool mirrored = false;
    LocPose pose{};
    float meanAbsResidual = 0.0f;
    float selectionScore = 0.0f;
    int usedSensors = 0;
    int scoredSensors = 0;
    int inlierSensors = 0;
    int xSensors = 0;
    int ySensors = 0;
};

struct SensorSample {
    float distance = -1.0f;
    bool usable = false;
};

float raycastCircle(float sx, float sy, float dirX, float dirY, float cx, float cy, float radius) {
    const float dx = sx - cx;
    const float dy = sy - cy;
    const float a = dirX * dirX + dirY * dirY;
    const float b = 2.0f * (dx * dirX + dy * dirY);
    const float c = dx * dx + dy * dy - radius * radius;
    const float disc = b * b - 4.0f * a * c;
    if (disc < 0.0f) {
        return -1.0f;
    }
    const float sqrtDisc = std::sqrt(disc);
    const float inv2a = 1.0f / (2.0f * a);
    const float t1 = (-b - sqrtDisc) * inv2a;
    const float t2 = (-b + sqrtDisc) * inv2a;
    float t = 1e9f;
    if (t1 > 0.0f) {
        t = std::min(t, t1);
    }
    if (t2 > 0.0f) {
        t = std::min(t, t2);
    }
    return t > 1e8f ? -1.0f : t;
}

float raycastRect(float sx, float sy, float dirX, float dirY, float minX, float maxX, float minY, float maxY) {
    const float eps = 1e-6f;
    float tMin = -1e9f;
    float tMax = 1e9f;

    if (std::fabs(dirX) < eps) {
        if (sx < minX || sx > maxX) {
            return -1.0f;
        }
    } else {
        const float tx1 = (minX - sx) / dirX;
        const float tx2 = (maxX - sx) / dirX;
        tMin = std::max(tMin, std::min(tx1, tx2));
        tMax = std::min(tMax, std::max(tx1, tx2));
    }

    if (std::fabs(dirY) < eps) {
        if (sy < minY || sy > maxY) {
            return -1.0f;
        }
    } else {
        const float ty1 = (minY - sy) / dirY;
        const float ty2 = (maxY - sy) / dirY;
        tMin = std::max(tMin, std::min(ty1, ty2));
        tMax = std::min(tMax, std::max(ty1, ty2));
    }

    if (tMax < 0.0f || tMin > tMax) {
        return -1.0f;
    }
    if (tMin >= 0.0f) {
        return tMin;
    }
    if (tMax >= 0.0f) {
        return tMax;
    }
    return -1.0f;
}

WallAxisDirection classifyWallAxisDirection(float heading) {
    const float normalized = wrapRad(heading);
    const float absHeading = std::fabs(normalized);
    if (std::fabs(normalized) <= kAxisClassifyToleranceRad) {
        return WallAxisDirection::PosY;
    }
    if (std::fabs(absHeading - static_cast<float>(M_PI)) <= kAxisClassifyToleranceRad) {
        return WallAxisDirection::NegY;
    }
    if (std::fabs(normalized - kPiOver2) <= kAxisClassifyToleranceRad) {
        return WallAxisDirection::PosX;
    }
    if (std::fabs(normalized + kPiOver2) <= kAxisClassifyToleranceRad) {
        return WallAxisDirection::NegX;
    }
    return WallAxisDirection::Unknown;
}

WallRayHit raycastField(const FieldConfig& field, const LocPose& pose, const SensorConfig& sensor) {
    const float sinT = std::sin(pose.theta);
    const float cosT = std::cos(pose.theta);
    const float sx = pose.x + sensor.dx * cosT + sensor.dy * sinT;
    const float sy = pose.y - sensor.dx * sinT + sensor.dy * cosT;
    const float heading = wrapRad(pose.theta + sensor.dtheta);
    const float dirX = std::sin(heading);
    const float dirY = std::cos(heading);
    const float eps = 1e-6f;
    WallRayHit best{1e9f, WallAxisDirection::Unknown};

    auto consider = [&](float distance, WallAxisDirection wall) {
        if (distance > 0.0f && distance < best.distance) {
            best = WallRayHit{distance, wall};
        }
    };
    auto considerWall = [&](float distance, WallAxisDirection wall, float along, float wallMin, float wallMax) {
        const bool attributable = along >= wallMin + kWallCornerMargin && along <= wallMax - kWallCornerMargin;
        consider(distance, attributable ? wall : WallAxisDirection::Unknown);
    };

    if (std::fabs(dirX) > eps) {
        const float t1 = (field.minX - sx) / dirX;
        const float y1 = sy + t1 * dirY;
        if (t1 > 0.0f && y1 >= field.minY && y1 <= field.maxY) {
            considerWall(t1, WallAxisDirection::NegX, y1, field.minY, field.maxY);
        }
        const float t2 = (field.maxX - sx) / dirX;
        const float y2 = sy + t2 * dirY;
        if (t2 > 0.0f && y2 >= field.minY && y2 <= field.maxY) {
            considerWall(t2, WallAxisDirection::PosX, y2, field.minY, field.maxY);
        }
    }
    if (std::fabs(dirY) > eps) {
        const float t3 = (field.minY - sy) / dirY;
        const float x3 = sx + t3 * dirX;
        if (t3 > 0.0f && x3 >= field.minX && x3 <= field.maxX) {
            considerWall(t3, WallAxisDirection::NegY, x3, field.minX, field.maxX);
        }
        const float t4 = (field.maxY - sy) / dirY;
        const float x4 = sx + t4 * dirX;
        if (t4 > 0.0f && x4 >= field.minX && x4 <= field.maxX) {
            considerWall(t4, WallAxisDirection::PosY, x4, field.minX, field.maxX);
        }
    }

    for (const auto& obstacle : field.obstacles) {
        float hit = -1.0f;
        if (obstacle.type == FieldConfig::Obstacle::Type::Circle) {
            hit = raycastCircle(sx, sy, dirX, dirY, obstacle.x, obstacle.y, obstacle.radius);
        } else {
            hit = raycastRect(sx, sy, dirX, dirY, obstacle.x - obstacle.halfW, obstacle.x + obstacle.halfW,
                              obstacle.y - obstacle.halfH, obstacle.y + obstacle.halfH);
        }
        consider(hit, WallAxisDirection::Unknown);
    }

    if (best.distance >= 1e8f) {
        return WallRayHit{};
    }
    return best;
}

bool sensorSampleUsable(const SensorSample& sample, const SensorConfig& sensor) {
    if (!sample.usable || sample.distance <= 0.0f) {
        return false;
    }
    return sample.distance >= sensor.minRange && sample.distance <= sensor.maxRange;
}

std::array<SensorSample, 4> captureSensorSamples(const std::array<SensorConfig, 4>& sensors) {
    std::array<SensorSample, 4> samples{};
    for (std::size_t i = 0; i < sensors.size(); ++i) {
        const SensorConfig& sensor = sensors[i];
        if (sensor.sensor == nullptr) {
            continue;
        }
        const std::int32_t distMm = sensor.sensor->get_distance();
        if (distMm <= 0 || distMm == PROS_ERR) {
            continue;
        }
        const float distanceIn = static_cast<float>(distMm) / 25.4f;
        samples[i].distance = distanceIn;
        samples[i].usable = distanceIn >= sensor.minRange && distanceIn <= sensor.maxRange;
    }
    return samples;
}

bool usedRaysEndOnAssignedWalls(const FieldConfig& field, const std::array<SensorSample, 4>& samples,
                                const std::array<SensorConfig, 4>& sensors,
                                const std::array<WallAxisDirection, 4>& axes, int mask, const LocPose& pose) {
    for (std::size_t i = 0; i < samples.size(); ++i) {
        if ((mask & (1 << static_cast<int>(i))) == 0) {
            continue;
        }
        const SensorConfig& sensor = sensors[i];
        if (!sensorSampleUsable(samples[i], sensor) || axes[i] == WallAxisDirection::Unknown) {
            continue;
        }
        if (raycastField(field, pose, sensor).wall != axes[i]) {
            return false;
        }
    }
    return true;
}

struct ResidualSummary {
    float meanAbsResidual = 0.0f;
    int scoredSensors = 0;
    int inlierSensors = 0;
};

ResidualSummary scorePoseResiduals(const FieldConfig& field, const std::array<SensorSample, 4>& samples,
                                   const std::array<SensorConfig, 4>& sensors, const LocPose& pose) {
    ResidualSummary summary{};
    float residualSum = 0.0f;
    for (std::size_t i = 0; i < samples.size(); ++i) {
        const SensorConfig& sensor = sensors[i];
        if (!sensorSampleUsable(samples[i], sensor)) {
            continue;
        }
        const float predicted = raycastField(field, pose, sensor).distance;
        if (predicted <= 0.0f) {
            continue;
        }
        const float residual = std::fabs(predicted - samples[i].distance);
        residualSum += residual;
        ++summary.scoredSensors;
        if (residual <= kRelocalizeOutlierThreshold) {
            ++summary.inlierSensors;
        }
    }
    if (summary.scoredSensors > 0) {
        summary.meanAbsResidual = residualSum / static_cast<float>(summary.scoredSensors);
    }
    return summary;
}

std::optional<WallSolveCandidate> solveCombinatoricWallPose(const FieldConfig& field, const LocPose& seed,
                                                            const std::array<SensorConfig, 4>& sensors,
                                                            const std::array<SensorSample, 4>& samples) {
    std::array<WallAxisDirection, 4> axes{};
    int usableAxisSensors = 0;
    for (std::size_t i = 0; i < samples.size(); ++i) {
        const SensorConfig& sensor = sensors[i];
        if (!sensorSampleUsable(samples[i], sensor)) {
            continue;
        }
        const WallAxisDirection axis = classifyWallAxisDirection(wrapRad(seed.theta + sensor.dtheta));
        axes[i] = axis;
        if (axis != WallAxisDirection::Unknown) {
            ++usableAxisSensors;
        }
    }

    WallSolveCandidate best{};
    best.pose.theta = seed.theta;
    best.selectionScore = 1e9f;
    int bestMask = 0;
    std::array<int, 16> solveMasks{};
    std::array<float, 16> solveX{};
    std::array<float, 16> solveY{};
    int solveCount = 0;

    for (int mask = 1; mask < (1 << static_cast<int>(samples.size())); ++mask) {
        WallSolveCandidate candidate{};
        candidate.pose.theta = seed.theta;
        float xSum = 0.0f;
        float ySum = 0.0f;

        for (std::size_t i = 0; i < samples.size(); ++i) {
            if ((mask & (1 << static_cast<int>(i))) == 0) {
                continue;
            }
            const SensorConfig& sensor = sensors[i];
            const WallAxisDirection axis = axes[i];
            if (!sensorSampleUsable(samples[i], sensor) || axis == WallAxisDirection::Unknown) {
                continue;
            }

            const float sinT = std::sin(candidate.pose.theta);
            const float cosT = std::cos(candidate.pose.theta);
            const float sensorGlobalX = sensor.dx * cosT + sensor.dy * sinT;
            const float sensorGlobalY = -sensor.dx * sinT + sensor.dy * cosT;
            const float sensorHeading = candidate.pose.theta + sensor.dtheta;
            const float rayDirX = std::sin(sensorHeading);
            const float rayDirY = std::cos(sensorHeading);

            switch (axis) {
                case WallAxisDirection::PosX:
                    xSum += field.maxX - rayDirX * samples[i].distance - sensorGlobalX;
                    ++candidate.xSensors;
                    ++candidate.usedSensors;
                    break;
                case WallAxisDirection::NegX:
                    xSum += field.minX - rayDirX * samples[i].distance - sensorGlobalX;
                    ++candidate.xSensors;
                    ++candidate.usedSensors;
                    break;
                case WallAxisDirection::PosY:
                    ySum += field.maxY - rayDirY * samples[i].distance - sensorGlobalY;
                    ++candidate.ySensors;
                    ++candidate.usedSensors;
                    break;
                case WallAxisDirection::NegY:
                    ySum += field.minY - rayDirY * samples[i].distance - sensorGlobalY;
                    ++candidate.ySensors;
                    ++candidate.usedSensors;
                    break;
                case WallAxisDirection::Unknown:
                    break;
            }
        }

        if (candidate.xSensors == 0 || candidate.ySensors == 0 || candidate.usedSensors < 2) {
            continue;
        }

        candidate.pose.x = xSum / static_cast<float>(candidate.xSensors);
        candidate.pose.y = ySum / static_cast<float>(candidate.ySensors);

        float residualSum = 0.0f;
        for (std::size_t i = 0; i < samples.size(); ++i) {
            const SensorConfig& sensor = sensors[i];
            const WallAxisDirection axis = axes[i];
            if (!sensorSampleUsable(samples[i], sensor) || axis == WallAxisDirection::Unknown) {
                continue;
            }

            const float sinT = std::sin(candidate.pose.theta);
            const float cosT = std::cos(candidate.pose.theta);
            const float sensorX = candidate.pose.x + sensor.dx * cosT + sensor.dy * sinT;
            const float sensorY = candidate.pose.y - sensor.dx * sinT + sensor.dy * cosT;
            const float sensorHeading = candidate.pose.theta + sensor.dtheta;
            const float rayDirX = std::sin(sensorHeading);
            const float rayDirY = std::cos(sensorHeading);

            float predicted = -1.0f;
            switch (axis) {
                case WallAxisDirection::PosX:
                    predicted = (field.maxX - sensorX) / rayDirX;
                    break;
                case WallAxisDirection::NegX:
                    predicted = (field.minX - sensorX) / rayDirX;
                    break;
                case WallAxisDirection::PosY:
                    predicted = (field.maxY - sensorY) / rayDirY;
                    break;
                case WallAxisDirection::NegY:
                    predicted = (field.minY - sensorY) / rayDirY;
                    break;
                case WallAxisDirection::Unknown:
                    break;
            }
            if (predicted <= 0.0f) {
                continue;
            }

            const float residual = std::fabs(predicted - samples[i].distance);
            residualSum += residual;
            ++candidate.scoredSensors;
            if (residual <= kRelocalizeOutlierThreshold) {
                ++candidate.inlierSensors;
            }
        }

        if (candidate.scoredSensors == 0 || candidate.inlierSensors < kRelocalizeMinInlierSensors) {
            continue;
        }

        candidate.meanAbsResidual = residualSum / static_cast<float>(candidate.scoredSensors);
        const bool insideField = candidate.pose.x >= field.minX && candidate.pose.x <= field.maxX &&
                                 candidate.pose.y >= field.minY && candidate.pose.y <= field.maxY;
        if (!insideField) {
            continue;
        }

        const float priorDistance = candidate.pose.distance(seed);
        const int ignoredSensors = std::max(0, usableAxisSensors - candidate.usedSensors);
        const int outlierSensors = std::max(0, candidate.scoredSensors - candidate.inlierSensors);
        candidate.selectionScore = candidate.meanAbsResidual + kDirectWallPriorWeight * priorDistance +
                                   kDirectWallIgnoredSensorPenalty * static_cast<float>(ignoredSensors) +
                                   kDirectWallOutlierPenalty * static_cast<float>(outlierSensors);
        candidate.valid = true;
        solveMasks[static_cast<std::size_t>(solveCount)] = mask;
        solveX[static_cast<std::size_t>(solveCount)] = candidate.pose.x;
        solveY[static_cast<std::size_t>(solveCount)] = candidate.pose.y;
        ++solveCount;
        if (!best.valid || candidate.selectionScore < best.selectionScore) {
            best = candidate;
            bestMask = mask;
        }
    }

    if (!best.valid) {
        return std::nullopt;
    }

    best.assignmentRejected =
        !usedRaysEndOnAssignedWalls(field, samples, sensors, axes, bestMask, best.pose);
    for (int j = 0; j < solveCount; ++j) {
        const LocPose alternative{solveX[static_cast<std::size_t>(j)], solveY[static_cast<std::size_t>(j)],
                                best.pose.theta};
        const int altMask = solveMasks[static_cast<std::size_t>(j)];
        if (altMask == bestMask ||
            usedRaysEndOnAssignedWalls(field, samples, sensors, axes, altMask, alternative)) {
            continue;
        }
        const ResidualSummary residuals = scorePoseResiduals(field, samples, sensors, alternative);
        if (residuals.inlierSensors < kMirrorCheckMinInlierSensors ||
            residuals.inlierSensors != residuals.scoredSensors) {
            continue;
        }
        best.mirrored = std::hypot(best.pose.x - alternative.x, best.pose.y - alternative.y) > kRelocalizeOutlierThreshold;
    }

    return best;
}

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

std::optional<RelocalizeResult> solveDirectWallPoseMvp(const FieldConfig& field, const LocPose& seed,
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
        if (measured < s.minRange || measured > s.maxRange) {
            continue;
        }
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

    if (used < 2 || bestScore > kRelocalizeOutlierThreshold) {
        return std::nullopt;
    }
    RelocalizeResult out{};
    out.pose = best;
    out.score = bestScore;
    out.valid = true;
    return out;
}

std::optional<RelocalizeResult> tryGatedDistanceReset(const FieldConfig& field, const LocPose& seed,
                                                      const std::array<SensorConfig, 4>& sensors,
                                                      const std::array<SensorSample, 4>& samples) {
    DistanceResetGates gates{};
    float bestScore = 1e9f;
    std::optional<LocPose> bestPose;

    const Pose odomSeed{inches(seed.x), inches(seed.y), radians(seed.theta)};
    for (std::size_t i = 0; i < sensors.size(); ++i) {
        const SensorConfig& sensor = sensors[i];
        if (!sensorSampleUsable(samples[i], sensor)) {
            continue;
        }
        const WallRayHit hit = raycastField(field, seed, sensor);
        if (hit.wall == WallAxisDirection::Unknown || hit.distance <= 0.0f) {
            continue;
        }
        const float residual = std::fabs(hit.distance - samples[i].distance);
        if (residual > static_cast<float>(gates.maxRangeMismatchIn)) {
            continue;
        }

        int wallAxis = 1;
        bool alongX = false;
        switch (hit.wall) {
        case WallAxisDirection::PosX:
            wallAxis = 1;
            alongX = true;
            break;
        case WallAxisDirection::NegX:
            wallAxis = -1;
            alongX = true;
            break;
        case WallAxisDirection::PosY:
            wallAxis = 1;
            alongX = false;
            break;
        case WallAxisDirection::NegY:
            wallAxis = -1;
            alongX = false;
            break;
        default:
            continue;
        }

        const std::optional<Pose> snapped =
            distanceResetPosition(field, odomSeed, inches(samples[i].distance), inches(hit.distance), wallAxis, alongX, gates);
        if (!snapped.has_value()) {
            continue;
        }
        if (residual < bestScore) {
            bestScore = residual;
            bestPose = LocPose{static_cast<float>(to_inches(snapped->x)), static_cast<float>(to_inches(snapped->y)),
                               seed.theta};
        }
    }

    if (!bestPose.has_value()) {
        return std::nullopt;
    }
    RelocalizeResult out{};
    out.pose = *bestPose;
    out.score = bestScore;
    out.valid = true;
    return out;
}

} // namespace

std::optional<RelocalizeResult> solveDirectWallPose(const FieldConfig& field, const LocPose& seed,
                                                    const std::array<SensorConfig, 4>& sensors) {
    const std::array<SensorSample, 4> samples = captureSensorSamples(sensors);
    const auto combinatoric = solveCombinatoricWallPose(field, seed, sensors, samples);
    if (combinatoric.has_value() && combinatoric->valid && !combinatoric->assignmentRejected && !combinatoric->mirrored &&
        combinatoric->inlierSensors >= kRelocalizeMinInlierSensors &&
        combinatoric->meanAbsResidual <= kRelocalizeMaxMeanResidual) {
        RelocalizeResult out{};
        out.pose = combinatoric->pose;
        out.pose.theta = seed.theta;
        out.score = combinatoric->meanAbsResidual;
        out.valid = true;
        return out;
    }
    if (const auto supplement = tryGatedDistanceReset(field, seed, sensors, samples); supplement.has_value()) {
        return supplement;
    }
    return solveDirectWallPoseMvp(field, seed, sensors);
}

std::optional<Pose> distanceResetPosition(const FieldConfig& field, Pose odomPose, Length measuredRange,
                                          Length nominalRange, int wallAxis, bool alongX, DistanceResetGates gates) {
    const double measured = to_inches(measuredRange);
    const double nominal = to_inches(nominalRange);
    if (std::fabs(measured - nominal) > gates.maxRangeMismatchIn) {
        return std::nullopt;
    }
    if (std::fabs(to_radians(odomPose.theta)) > gates.maxAbsHeadingRad) {
        return std::nullopt;
    }

    const double x = to_inches(odomPose.x);
    const double y = to_inches(odomPose.y);
    Pose corrected = odomPose;
    if (alongX) {
        const double wall = wallAxis > 0 ? field.maxX : field.minX;
        corrected.x = inches(wall - static_cast<double>(wallAxis) * measured);
        if (std::fabs(x - to_inches(corrected.x)) > gates.maxOdomMismatchIn) {
            return std::nullopt;
        }
    } else {
        const double wall = wallAxis > 0 ? field.maxY : field.minY;
        corrected.y = inches(wall - static_cast<double>(wallAxis) * measured);
        if (std::fabs(y - to_inches(corrected.y)) > gates.maxOdomMismatchIn) {
            return std::nullopt;
        }
    }
    return corrected;
}

std::optional<Pose> plannedBeamReset(const FieldConfig& field, Pose odomPose, Length expectedRange, int wallAxis,
                                     bool alongX) {
    return distanceResetPosition(field, odomPose, expectedRange, expectedRange, wallAxis, alongX);
}

} // namespace autumn::localization