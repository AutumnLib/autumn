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

// Polyline through waypoints without spline smoothing (CSV / pursuit paths).
PlannedPath plannedPathFromPolyline(const std::vector<PathWaypoint>& waypoints);

// LemLib v0.5 / path.jerryio export: parse, clean, then resample as a polyline (not Catmull–Rom).
PlannedPath plannedPathFromJerryIO(const char* text);

std::vector<double> planPathSpeeds(const PlannedPath& path, double maxSpeedIps, double maxAccelIps2,
                                     double maxLateralAccelIps2, double startSpeedIps, double endSpeedIps,
                                     bool limitStart);

std::vector<double> planPathTimes(const PlannedPath& path, const std::vector<double>& speedsIps);

struct MotionProfile {
    double distanceIn = 0.0;
    double maxSpeedIps = 0.0;
    double maxAccelIps2 = 0.0;
    double startSpeedIps = 0.0;
    double endSpeedIps = 0.0;
    double peakSpeedIps = 0.0;
    double accelTimeSec = 0.0;
    double cruiseTimeSec = 0.0;
    double decelTimeSec = 0.0;
    double totalTimeSec = 0.0;
};

MotionProfile makeMotionProfile(double distanceIn, double maxSpeedIps, double maxAccelIps2, double startSpeedIps = 0.0,
                                double endSpeedIps = 0.0);

void motionProfileAt(const MotionProfile& profile, double timeSec, double& positionIn, double& speedIps,
                     double& accelIps2);

void ramsete(double xIn, double yIn, double headingDeg, double refXIn, double refYIn, double refHeadingDeg,
             double refSpeedIps, double refTurnRateRadps, double& speedIps, double& turnRateRadps);

int closestPathSample(const PlannedPath& path, double xIn, double yIn, int startIndex);

bool lookaheadPathPoint(const PlannedPath& path, double xIn, double yIn, double lookaheadIn, int fromIndex,
                          double& targetXIn, double& targetYIn);

double curvatureToPoint(double xIn, double yIn, double headingDeg, double targetXIn, double targetYIn);

} // namespace autumn