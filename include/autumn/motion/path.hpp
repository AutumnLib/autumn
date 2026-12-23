#pragma once

#include <cstddef>
#include <vector>

namespace autumn {

// Column 3 of a path file is a raw number until a follower method names the unit.
enum class PathColumn3Unit {
    Raw,
    Command0127,
    FractionCap,
};

struct PathKnot {
    double xIn = 0.0;
    double yIn = 0.0;
    double column3 = 0.0;
};

struct ParsedPath {
    std::vector<PathKnot> knots;
    PathColumn3Unit column3Unit = PathColumn3Unit::Raw;
    double decelRate = 0.0;
    double topSpeed = 127.0;
};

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

// One plan for a PlannedPath. Trackers consume this; they do not call planPathSpeeds.
struct PathPlan {
    std::vector<double> speedsIps;
    std::vector<double> timesSec;
};

// One parser for LemLib / jerryio text. Column 3 stays a raw number; unit is Raw.
ParsedPath parsePathText(const char* text, double defaultColumn3 = 0.0);

// Tag column 3 for the chosen method. Does not rewrite the raw numbers.
void setPathColumn3Unit(ParsedPath& parsed, PathColumn3Unit unit);

// Explicit 0–127 → fraction map for planned modes. Not used by default follow().
double column3FractionCap(double column3);

// Waypoints for resample. Command0127 keeps speedLimit 1; FractionCap maps column 3.
std::vector<PathWaypoint> waypointsFromParsed(const ParsedPath& parsed);

// Per-sample 0–127 commands for LemLib pursuit. Interpolates when samples != knots.
std::vector<double> pursuitCommandsFromParsed(const ParsedPath& parsed, const PlannedPath& planned);

PlannedPath plannedPathFromWaypoints(const std::vector<PathWaypoint>& waypoints);

// Polyline through original knots. Heading filled; curvature left 0. Default follow().
PlannedPath plannedPathFromPolyline(const std::vector<PathWaypoint>& waypoints);

// 1 inch resample of polyline chords. Fills heading and curvature for planned modes.
PlannedPath plannedPathFromPolylineResampled(const std::vector<PathWaypoint>& waypoints);

// LemLib v0.5 / path.jerryio export: parse, clean, then resample as a polyline (not Catmull–Rom).
PlannedPath plannedPathFromJerryIO(const char* text);

std::vector<double> planPathSpeeds(const PlannedPath& path, double maxSpeedIps, double maxAccelIps2,
                                     double maxLateralAccelIps2, double startSpeedIps, double endSpeedIps,
                                     bool limitStart);

std::vector<double> planPathTimes(const PlannedPath& path, const std::vector<double>& speedsIps);

PathPlan planPath(const PlannedPath& path, double maxSpeedIps, double maxAccelIps2, double maxLateralAccelIps2,
                  double startSpeedIps, double endSpeedIps, bool limitStart);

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
