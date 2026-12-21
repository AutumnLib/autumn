#pragma once

#include "pros/distance.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace autumn::test {

/** First intersection with an axis-aligned field boundary (inches). Returns -1 if no hit. */
inline float raycastToFieldBounds(float minX,
                                  float maxX,
                                  float minY,
                                  float maxY,
                                  float sx,
                                  float sy,
                                  float dirX,
                                  float dirY) {
    const float eps = 1e-6f;
    float best = 1e9f;

    if (std::fabs(dirX) > eps) {
        const float tEast = (maxX - sx) / dirX;
        if (tEast > eps) {
            best = std::min(best, tEast);
        }
        const float tWest = (minX - sx) / dirX;
        if (tWest > eps) {
            best = std::min(best, tWest);
        }
    }
    if (std::fabs(dirY) > eps) {
        const float tNorth = (maxY - sy) / dirY;
        if (tNorth > eps) {
            best = std::min(best, tNorth);
        }
        const float tSouth = (minY - sy) / dirY;
        if (tSouth > eps) {
            best = std::min(best, tSouth);
        }
    }

    if (best > 1e8f) {
        return -1.0f;
    }
    return best;
}

struct SimDistanceMount {
    pros::Distance* sensor = nullptr;
    float dx = 0.0f; // inches, +right
    float dy = 0.0f; // inches, +forward
    float dtheta = 0.0f; // radians, +clockwise
};

/** LemLib/sim frame: heading 0 = +y, clockwise positive. */
inline void publishSimDistanceReading(const SimDistanceMount& mount,
                                      float robotX,
                                      float robotY,
                                      float robotTheta,
                                      float minX,
                                      float maxX,
                                      float minY,
                                      float maxY) {
    if (mount.sensor == nullptr) {
        return;
    }

    const float sinT = std::sin(robotTheta);
    const float cosT = std::cos(robotTheta);
    const float sx = robotX + mount.dx * cosT + mount.dy * sinT;
    const float sy = robotY - mount.dx * sinT + mount.dy * cosT;

    const float heading = robotTheta + mount.dtheta;
    const float dirX = std::sin(heading);
    const float dirY = std::cos(heading);

    const float inches = raycastToFieldBounds(minX, maxX, minY, maxY, sx, sy, dirX, dirY);
    if (inches < 0.0f) {
        mount.sensor->setDistanceMm(9999);
        mount.sensor->setConfidence(0);
        return;
    }

    mount.sensor->setDistanceMm(static_cast<std::int32_t>(std::lround(inches * 25.4f)));
    mount.sensor->setConfidence(55);
    mount.sensor->setObjectSize(200);
}

} // namespace autumn::test