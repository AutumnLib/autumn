#pragma once

#include <cstddef>
#include <vector>

namespace autumn {

struct PathWaypoint {
    double xIn = 0.0;
    double yIn = 0.0;
    double speedLimit = 1.0;
};

struct PathSample {
    double xIn = 0.0;
    double yIn = 0.0;
    double distanceIn = 0.0;
    double headingDeg = 0.0;
    double curvature = 0.0;
    double speedLimit = 1.0;
};

struct PlannedPath {
    std::vector<PathSample> samples;
    double lengthIn = 0.0;
};

PlannedPath plannedPathFromWaypoints(const std::vector<PathWaypoint>& waypoints);

std::vector<double> planPathSpeeds(const PlannedPath& path, double maxSpeedIps, double maxAccelIps2,
                                     double maxLateralAccelIps2, double startSpeedIps, double endSpeedIps,
                                     bool limitStart);

std::vector<double> planPathTimes(const PlannedPath& path, const std::vector<double>& speedsIps);

} // namespace autumn