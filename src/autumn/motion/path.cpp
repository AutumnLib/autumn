#include "autumn/motion/path.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <sstream>
#include <string>
#include <vector>

namespace autumn {

namespace {

constexpr double kSampleSpacingIn = 1.0;

void catmullRom(const PathWaypoint& p0, const PathWaypoint& p1, const PathWaypoint& p2, const PathWaypoint& p3,
                  double u, double& x, double& y) {
    const double t0 = 0.0;
    const double t1 = t0 + std::max(std::hypot(p1.xIn - p0.xIn, p1.yIn - p0.yIn), 1e-4);
    const double t2 = t1 + std::max(std::hypot(p2.xIn - p1.xIn, p2.yIn - p1.yIn), 1e-4);
    const double t3 = t2 + std::max(std::hypot(p3.xIn - p2.xIn, p3.yIn - p2.yIn), 1e-4);
    const double t = t1 + u * (t2 - t1);

    const double a1x = (t1 - t) / (t1 - t0) * p0.xIn + (t - t0) / (t1 - t0) * p1.xIn;
    const double a1y = (t1 - t) / (t1 - t0) * p0.yIn + (t - t0) / (t1 - t0) * p1.yIn;
    const double a2x = (t2 - t) / (t2 - t1) * p1.xIn + (t - t1) / (t2 - t1) * p2.xIn;
    const double a2y = (t2 - t) / (t2 - t1) * p1.yIn + (t - t1) / (t2 - t1) * p2.yIn;
    const double a3x = (t3 - t) / (t3 - t2) * p2.xIn + (t - t2) / (t3 - t2) * p3.xIn;
    const double a3y = (t3 - t) / (t3 - t2) * p2.yIn + (t - t2) / (t3 - t2) * p3.yIn;

    const double b1x = (t2 - t) / (t2 - t0) * a1x + (t - t0) / (t2 - t0) * a2x;
    const double b1y = (t2 - t) / (t2 - t0) * a1y + (t - t0) / (t2 - t0) * a2y;
    const double b2x = (t3 - t) / (t3 - t1) * a2x + (t - t1) / (t3 - t1) * a3x;
    const double b2y = (t3 - t) / (t3 - t1) * a2y + (t - t1) / (t3 - t1) * a3y;

    x = (t2 - t) / (t2 - t1) * b1x + (t - t1) / (t2 - t1) * b2x;
    y = (t2 - t) / (t2 - t1) * b1y + (t - t1) / (t2 - t1) * b2y;
}

PlannedPath resampleDense(const std::vector<PathWaypoint>& dense) {
    PlannedPath path;
    if (dense.empty()) {
        return path;
    }

    PathSample first{dense.front().xIn, dense.front().yIn, 0.0, 0.0, 0.0, dense.front().speedLimit};
    path.samples.push_back(first);

    double carried = 0.0;
    for (std::size_t i = 1; i < dense.size(); ++i) {
        const double x0 = dense[i - 1].xIn;
        const double y0 = dense[i - 1].yIn;
        const double seg = std::hypot(dense[i].xIn - x0, dense[i].yIn - y0);
        double along = kSampleSpacingIn - carried;
        while (along <= seg) {
            const double fraction = along / seg;
            PathSample sample{x0 + (dense[i].xIn - x0) * fraction,
                              y0 + (dense[i].yIn - y0) * fraction,
                              0.0,
                              0.0,
                              0.0,
                              dense[i - 1].speedLimit + (dense[i].speedLimit - dense[i - 1].speedLimit) * fraction};
            path.samples.push_back(sample);
            along += kSampleSpacingIn;
        }
        carried = seg - (along - kSampleSpacingIn);
    }

    const PathWaypoint& last = dense.back();
    PathSample& end = path.samples.back();
    if (std::hypot(end.xIn - last.xIn, end.yIn - last.yIn) > 0.05) {
        path.samples.push_back(PathSample{last.xIn, last.yIn, 0.0, 0.0, 0.0, last.speedLimit});
    }

    const std::size_t count = path.samples.size();
    for (std::size_t i = 1; i < count; ++i) {
        path.samples[i].distanceIn =
            path.samples[i - 1].distanceIn +
            std::hypot(path.samples[i].xIn - path.samples[i - 1].xIn, path.samples[i].yIn - path.samples[i - 1].yIn);
    }
    path.lengthIn = path.samples.back().distanceIn;

    for (std::size_t i = 0; i < count; ++i) {
        std::size_t a = i > 0 ? i - 1 : i;
        std::size_t b = i + 1 < count ? i + 1 : i;
        if (a != b) {
            path.samples[i].headingDeg = std::atan2(path.samples[b].xIn - path.samples[a].xIn,
                                                    path.samples[b].yIn - path.samples[a].yIn) *
                                           180.0 / M_PI;
        } else if (i > 0) {
            path.samples[i].headingDeg = path.samples[i - 1].headingDeg;
        }

        if (i >= 2 && i + 2 < count) {
            const PathSample& p = path.samples[i - 2];
            const PathSample& q = path.samples[i];
            const PathSample& r = path.samples[i + 2];
            const double cross = (q.xIn - p.xIn) * (r.yIn - q.yIn) - (q.yIn - p.yIn) * (r.xIn - q.xIn);
            const double lengths = std::hypot(q.xIn - p.xIn, q.yIn - p.yIn) * std::hypot(r.xIn - q.xIn, r.yIn - q.yIn) *
                                   std::hypot(r.xIn - p.xIn, r.yIn - p.yIn);
            path.samples[i].curvature = lengths > 1e-9 ? -2.0 * cross / lengths : 0.0;
        }
    }

    if (count >= 5) {
        path.samples[0].curvature = path.samples[1].curvature = path.samples[2].curvature;
        path.samples[count - 1].curvature = path.samples[count - 2].curvature =
            path.samples[count - 3].curvature;
    }

    return path;
}

} // namespace

ParsedPath parsePathText(const char* text, double defaultColumn3) {
    ParsedPath parsed;
    parsed.column3Unit = PathColumn3Unit::Raw;
    if (text == nullptr || text[0] == '\0') {
        return parsed;
    }

    std::istringstream stream(text);
    std::string line;
    bool afterEnd = false;
    int settingsRead = 0;
    while (std::getline(stream, line)) {
        if (!line.empty() && line.back() == '\r') {
            line.pop_back();
        }
        const std::size_t first = line.find_first_not_of(" \t");
        if (first == std::string::npos) {
            continue;
        }
        const char* start = line.c_str() + first;
        if (start[0] == '#') {
            continue;
        }
        if (std::strncmp(start, "endData", 7) == 0) {
            afterEnd = true;
            continue;
        }
        if (afterEnd) {
            if (settingsRead >= 2 ||
                std::sscanf(start, "%lf", settingsRead == 0 ? &parsed.decelRate : &parsed.topSpeed) != 1) {
                break;
            }
            settingsRead++;
            continue;
        }
        double x = 0.0;
        double y = 0.0;
        double column3 = defaultColumn3;
        if (std::sscanf(start, "%lf , %lf , %lf", &x, &y, &column3) >= 2 ||
            std::sscanf(start, "%lf,%lf,%lf", &x, &y, &column3) >= 2) {
            parsed.knots.push_back(PathKnot{x, y, column3});
        }
    }
    return parsed;
}

void setPathColumn3Unit(ParsedPath& parsed, PathColumn3Unit unit) { parsed.column3Unit = unit; }

double column3FractionCap(double column3) { return std::min(1.0, std::max(0.05, column3 / 127.0)); }

std::vector<PathWaypoint> waypointsFromParsed(const ParsedPath& parsed) {
    std::vector<PathWaypoint> waypoints;
    waypoints.reserve(parsed.knots.size());
    for (const PathKnot& knot : parsed.knots) {
        double speedLimit = 1.0;
        if (parsed.column3Unit == PathColumn3Unit::FractionCap) {
            speedLimit = column3FractionCap(knot.column3);
        }
        waypoints.push_back(PathWaypoint{knot.xIn, knot.yIn, speedLimit});
    }
    return waypoints;
}

std::vector<double> pursuitCommandsFromParsed(const ParsedPath& parsed, const PlannedPath& planned) {
    const std::size_t sampleCount = planned.samples.size();
    std::vector<double> commands(sampleCount, 0.0);
    if (parsed.knots.empty() || sampleCount == 0) {
        return commands;
    }
    if (parsed.knots.size() == sampleCount) {
        for (std::size_t i = 0; i < sampleCount; ++i) {
            commands[i] = parsed.knots[i].column3;
        }
        return commands;
    }

    std::vector<double> knotDistance(parsed.knots.size(), 0.0);
    for (std::size_t i = 1; i < parsed.knots.size(); ++i) {
        knotDistance[i] = knotDistance[i - 1] + std::hypot(parsed.knots[i].xIn - parsed.knots[i - 1].xIn,
                                                           parsed.knots[i].yIn - parsed.knots[i - 1].yIn);
    }
    std::size_t knot = 0;
    for (std::size_t i = 0; i < sampleCount; ++i) {
        const double distance = planned.samples[i].distanceIn;
        while (knot + 1 < parsed.knots.size() && knotDistance[knot + 1] < distance) {
            ++knot;
        }
        if (knot + 1 >= parsed.knots.size()) {
            commands[i] = parsed.knots.back().column3;
            continue;
        }
        const double span = knotDistance[knot + 1] - knotDistance[knot];
        const double blend = span > 1e-9 ? (distance - knotDistance[knot]) / span : 0.0;
        commands[i] = parsed.knots[knot].column3 +
                      (parsed.knots[knot + 1].column3 - parsed.knots[knot].column3) * std::min(std::max(blend, 0.0), 1.0);
    }
    return commands;
}

PlannedPath plannedPathFromPolyline(const std::vector<PathWaypoint>& waypoints) {
    PlannedPath path;
    if (waypoints.empty()) {
        return path;
    }
    const std::size_t count = waypoints.size();
    path.samples.reserve(count);
    double distance = 0.0;
    for (std::size_t i = 0; i < count; ++i) {
        if (i > 0) {
            distance += std::hypot(waypoints[i].xIn - waypoints[i - 1].xIn, waypoints[i].yIn - waypoints[i - 1].yIn);
        }
        PathSample sample{waypoints[i].xIn, waypoints[i].yIn, distance, 0.0, 0.0, waypoints[i].speedLimit};
        path.samples.push_back(sample);
    }
    path.lengthIn = distance;
    for (std::size_t i = 0; i < count; ++i) {
        std::size_t a = i > 0 ? i - 1 : i;
        std::size_t b = i + 1 < count ? i + 1 : i;
        if (a != b) {
            path.samples[i].headingDeg =
                std::atan2(path.samples[b].xIn - path.samples[a].xIn, path.samples[b].yIn - path.samples[a].yIn) *
                180.0 / M_PI;
        } else if (i > 0) {
            path.samples[i].headingDeg = path.samples[i - 1].headingDeg;
        }
    }
    return path;
}

PlannedPath plannedPathFromPolylineResampled(const std::vector<PathWaypoint>& waypoints) {
    return resampleDense(waypoints);
}

PlannedPath plannedPathFromWaypoints(const std::vector<PathWaypoint>& waypoints) {
    if (waypoints.size() < 2) {
        return resampleDense(waypoints);
    }

    std::vector<PathWaypoint> padded;
    const std::size_t count = waypoints.size();
    padded.push_back(PathWaypoint{2.0 * waypoints[0].xIn - waypoints[1].xIn, 2.0 * waypoints[0].yIn - waypoints[1].yIn,
                                  waypoints[0].speedLimit});
    padded.insert(padded.end(), waypoints.begin(), waypoints.end());
    padded.push_back(PathWaypoint{
        2.0 * waypoints[count - 1].xIn - waypoints[count - 2].xIn,
        2.0 * waypoints[count - 1].yIn - waypoints[count - 2].yIn, waypoints[count - 1].speedLimit});

    std::vector<PathWaypoint> dense;
    for (std::size_t i = 1; i + 2 < padded.size(); ++i) {
        const int steps = 50;
        for (int k = (i == 1 ? 0 : 1); k <= steps; ++k) {
            const double u = static_cast<double>(k) / steps;
            double x = 0.0;
            double y = 0.0;
            catmullRom(padded[i - 1], padded[i], padded[i + 1], padded[i + 2], u, x, y);
            dense.push_back(PathWaypoint{
                x,
                y,
                padded[i].speedLimit + (padded[i + 1].speedLimit - padded[i].speedLimit) * u,
            });
        }
    }
    return resampleDense(dense);
}

PlannedPath plannedPathFromJerryIO(const char* text) {
    ParsedPath parsed = parsePathText(text, 127.0);
    std::vector<PathWaypoint> points;
    points.reserve(parsed.knots.size());
    for (const PathKnot& knot : parsed.knots) {
        points.push_back(PathWaypoint{knot.xIn, knot.yIn, knot.column3});
    }

    std::size_t n = points.size();
    if (n >= 3 && points[n - 1].speedLimit == 0.0 &&
        std::abs(std::hypot(points[n - 1].xIn - points[n - 2].xIn, points[n - 1].yIn - points[n - 2].yIn) - 20.0) <
            0.5) {
        points.pop_back();
    }

    std::vector<PathWaypoint> clean;
    for (const PathWaypoint& point : points) {
        if (clean.empty() ||
            std::hypot(point.xIn - clean.back().xIn, point.yIn - clean.back().yIn) > 0.01) {
            clean.push_back(point);
        }
    }
    n = clean.size();
    if (n < 2) {
        return resampleDense(clean);
    }

    const double decelRate = parsed.decelRate;
    const double topSpeed = parsed.topSpeed;
    if (decelRate > 0.0 && clean[n - 1].speedLimit == 0.0) {
        std::size_t i = n - 1;
        while (i > 0) {
            const double ramp =
                std::sqrt(clean[i].speedLimit * clean[i].speedLimit +
                          2.0 * decelRate * std::hypot(clean[i].xIn - clean[i - 1].xIn, clean[i].yIn - clean[i - 1].yIn));
            if (clean[i - 1].speedLimit < ramp - 1.5) {
                break;
            }
            i--;
        }
        const double beforeRamp = i > 0 ? clean[i - 1].speedLimit : topSpeed;
        for (std::size_t k = i; k < n; ++k) {
            clean[k].speedLimit = beforeRamp;
        }
    }
    for (std::size_t i = 0; i < n; ++i) {
        clean[i].speedLimit = column3FractionCap(clean[i].speedLimit);
    }
    return resampleDense(clean);
}

std::vector<double> planPathSpeeds(const PlannedPath& path, double maxSpeedIps, double maxAccelIps2,
                                   double maxLateralAccelIps2, double startSpeedIps, double endSpeedIps,
                                   bool limitStart) {
    const std::size_t count = path.samples.size();
    std::vector<double> speeds(count, 0.0);
    for (std::size_t i = 0; i < count; ++i) {
        double limit = maxSpeedIps * path.samples[i].speedLimit;
        const double curvature = std::abs(path.samples[i].curvature);
        if (curvature > 1e-6) {
            limit = std::min(limit, std::sqrt(maxLateralAccelIps2 / curvature));
        }
        speeds[i] = limit;
    }
    if (count == 0) {
        return speeds;
    }

    if (limitStart) {
        speeds[0] = std::min(speeds[0], startSpeedIps);
        for (std::size_t i = 1; i < count; ++i) {
            const double gap = path.samples[i].distanceIn - path.samples[i - 1].distanceIn;
            speeds[i] = std::min(speeds[i], std::sqrt(speeds[i - 1] * speeds[i - 1] + 2.0 * maxAccelIps2 * gap));
        }
    }

    speeds[count - 1] = std::min(speeds[count - 1], endSpeedIps);
    for (std::size_t i = count - 1; i > 0; --i) {
        const double gap = path.samples[i].distanceIn - path.samples[i - 1].distanceIn;
        speeds[i - 1] = std::min(speeds[i - 1], std::sqrt(speeds[i] * speeds[i] + 2.0 * maxAccelIps2 * gap));
    }
    return speeds;
}

std::vector<double> planPathTimes(const PlannedPath& path, const std::vector<double>& speedsIps) {
    const std::size_t count = path.samples.size();
    std::vector<double> times(count, 0.0);
    for (std::size_t i = 1; i < count; ++i) {
        const double gap = path.samples[i].distanceIn - path.samples[i - 1].distanceIn;
        const double average = std::max((speedsIps[i - 1] + speedsIps[i]) / 2.0, 0.5);
        times[i] = times[i - 1] + gap / average;
    }
    return times;
}

PathPlan planPath(const PlannedPath& path, double maxSpeedIps, double maxAccelIps2, double maxLateralAccelIps2,
                  double startSpeedIps, double endSpeedIps, bool limitStart) {
    PathPlan plan;
    plan.speedsIps = planPathSpeeds(path, maxSpeedIps, maxAccelIps2, maxLateralAccelIps2, startSpeedIps, endSpeedIps,
                                    limitStart);
    plan.timesSec = planPathTimes(path, plan.speedsIps);
    return plan;
}

MotionProfile makeMotionProfile(double distanceIn, double maxSpeedIps, double maxAccelIps2, double startSpeedIps,
                                double endSpeedIps) {
    MotionProfile profile;
    profile.distanceIn = distanceIn;
    profile.maxSpeedIps = std::abs(maxSpeedIps);
    profile.maxAccelIps2 = std::max(std::abs(maxAccelIps2), 1e-6);
    const double distance = std::abs(distanceIn);
    const double accel = profile.maxAccelIps2;
    double v0 = std::min(std::abs(startSpeedIps), profile.maxSpeedIps);
    double v1 = std::min(std::abs(endSpeedIps), profile.maxSpeedIps);
    if (v0 * v0 - 2.0 * accel * distance > v1 * v1) {
        v1 = std::sqrt(v0 * v0 - 2.0 * accel * distance);
    }
    if (v1 * v1 - 2.0 * accel * distance > v0 * v0) {
        v1 = std::sqrt(v0 * v0 + 2.0 * accel * distance);
    }
    double peak = std::min(profile.maxSpeedIps, std::sqrt((2.0 * accel * distance + v0 * v0 + v1 * v1) / 2.0));
    peak = std::max(peak, std::max(v0, v1));
    profile.startSpeedIps = v0;
    profile.endSpeedIps = v1;
    profile.peakSpeedIps = peak;
    profile.accelTimeSec = (peak - v0) / accel;
    profile.decelTimeSec = (peak - v1) / accel;
    const double accelDistance = (peak * peak - v0 * v0) / (2.0 * accel);
    const double decelDistance = (peak * peak - v1 * v1) / (2.0 * accel);
    const double cruiseDistance = std::max(0.0, distance - accelDistance - decelDistance);
    profile.cruiseTimeSec = peak > 1e-9 ? cruiseDistance / peak : 0.0;
    profile.totalTimeSec = profile.accelTimeSec + profile.cruiseTimeSec + profile.decelTimeSec;
    return profile;
}

void motionProfileAt(const MotionProfile& profile, double timeSec, double& positionIn, double& speedIps,
                     double& accelIps2) {
    const double sign = profile.distanceIn < 0.0 ? -1.0 : 1.0;
    const double accel = profile.maxAccelIps2;
    const double v0 = profile.startSpeedIps;
    const double peak = profile.peakSpeedIps;
    const double accelDistance = (peak * peak - v0 * v0) / (2.0 * accel);
    const double cruiseDistance = peak * profile.cruiseTimeSec;

    if (timeSec <= 0.0) {
        positionIn = 0.0;
        speedIps = v0;
        accelIps2 = profile.accelTimeSec > 0.0 ? accel : 0.0;
    } else if (timeSec < profile.accelTimeSec) {
        positionIn = v0 * timeSec + 0.5 * accel * timeSec * timeSec;
        speedIps = v0 + accel * timeSec;
        accelIps2 = accel;
    } else if (timeSec < profile.accelTimeSec + profile.cruiseTimeSec) {
        positionIn = accelDistance + peak * (timeSec - profile.accelTimeSec);
        speedIps = peak;
        accelIps2 = 0.0;
    } else if (timeSec < profile.totalTimeSec) {
        const double into = timeSec - profile.accelTimeSec - profile.cruiseTimeSec;
        positionIn = accelDistance + cruiseDistance + peak * into - 0.5 * accel * into * into;
        speedIps = peak - accel * into;
        accelIps2 = -accel;
    } else {
        positionIn = std::abs(profile.distanceIn);
        speedIps = profile.endSpeedIps;
        accelIps2 = 0.0;
    }

    positionIn *= sign;
    speedIps *= sign;
    accelIps2 *= sign;
}

int closestPathSample(const PlannedPath& path, double xIn, double yIn, int startIndex) {
    const int count = static_cast<int>(path.samples.size());
    int best = startIndex < 0 ? 0 : (startIndex >= count ? count - 1 : startIndex);
    double bestDistance = 1e18;
    const int stop = startIndex + 40 < count ? startIndex + 40 : count;
    for (int i = best; i < stop; ++i) {
        const double distance = std::hypot(path.samples[static_cast<std::size_t>(i)].xIn - xIn,
                                         path.samples[static_cast<std::size_t>(i)].yIn - yIn);
        if (distance < bestDistance) {
            bestDistance = distance;
            best = i;
        }
    }
    return best;
}

bool lookaheadPathPoint(const PlannedPath& path, double xIn, double yIn, double lookaheadIn, int fromIndex,
                          double& targetXIn, double& targetYIn) {
    const int count = static_cast<int>(path.samples.size());
    if (count == 0) {
        return false;
    }
    bool found = false;
    int stop = fromIndex + static_cast<int>(lookaheadIn * 3.0) + 5;
    if (stop > count - 1) {
        stop = count - 1;
    }
    const int start = fromIndex < 0 ? 0 : fromIndex;
    for (int i = start; i < stop; ++i) {
        const PathSample& a = path.samples[static_cast<std::size_t>(i)];
        const PathSample& b = path.samples[static_cast<std::size_t>(i + 1)];
        const double dx = b.xIn - a.xIn;
        const double dy = b.yIn - a.yIn;
        const double fx = a.xIn - xIn;
        const double fy = a.yIn - yIn;
        const double qa = dx * dx + dy * dy;
        const double qb = 2.0 * (fx * dx + fy * dy);
        const double qc = fx * fx + fy * fy - lookaheadIn * lookaheadIn;
        const double discriminant = qb * qb - 4.0 * qa * qc;
        if (qa < 1e-12 || discriminant < 0.0) {
            continue;
        }
        const double root = std::sqrt(discriminant);
        const double t2 = (-qb + root) / (2.0 * qa);
        const double t1 = (-qb - root) / (2.0 * qa);
        const double t = (t2 >= 0.0 && t2 <= 1.0) ? t2 : ((t1 >= 0.0 && t1 <= 1.0) ? t1 : -1.0);
        if (t >= 0.0) {
            targetXIn = a.xIn + dx * t;
            targetYIn = a.yIn + dy * t;
            found = true;
        }
    }

    const PathSample& end = path.samples.back();
    const double ex = end.xIn - xIn;
    const double ey = end.yIn - yIn;
    if (!found && std::hypot(ex, ey) <= lookaheadIn) {
        const double ux = std::sin(end.headingDeg * M_PI / 180.0);
        const double uy = std::cos(end.headingDeg * M_PI / 180.0);
        const double along = ex * ux + ey * uy;
        const double past =
            -along + std::sqrt(std::max(0.0, along * along - (ex * ex + ey * ey) + lookaheadIn * lookaheadIn));
        targetXIn = end.xIn + ux * past;
        targetYIn = end.yIn + uy * past;
        found = true;
    }
    return found;
}

double curvatureToPoint(double xIn, double yIn, double headingDeg, double targetXIn, double targetYIn) {
    const double heading = headingDeg * M_PI / 180.0;
    const double dx = targetXIn - xIn;
    const double dy = targetYIn - yIn;
    const double localX = dx * std::cos(heading) - dy * std::sin(heading);
    const double localY = dx * std::sin(heading) + dy * std::cos(heading);
    const double distanceSquared = localX * localX + localY * localY;
    return distanceSquared > 1e-9 ? 2.0 * localX / distanceSquared : 0.0;
}

void ramsete(double xIn, double yIn, double headingDeg, double refXIn, double refYIn, double refHeadingDeg,
             double refSpeedIps, double refTurnRateRadps, double& speedIps, double& turnRateRadps) {
    constexpr double b = 12.0 * 0.0254 * 0.0254;
    constexpr double zeta = 0.7;
    const double theta = M_PI / 2.0 - headingDeg * M_PI / 180.0;
    const double refTheta = M_PI / 2.0 - refHeadingDeg * M_PI / 180.0;
    const double dx = refXIn - xIn;
    const double dy = refYIn - yIn;
    const double errorX = std::cos(theta) * dx + std::sin(theta) * dy;
    const double errorY = -std::sin(theta) * dx + std::cos(theta) * dy;
    const double errorTheta = std::remainder(refTheta - theta, 2.0 * M_PI);
    const double refOmega = -refTurnRateRadps;
    const double k = std::max(2.0 * zeta * std::sqrt(refOmega * refOmega + b * refSpeedIps * refSpeedIps), 1.5);
    const double sinc = std::abs(errorTheta) < 1e-6 ? 1.0 : std::sin(errorTheta) / errorTheta;
    speedIps = refSpeedIps * std::cos(errorTheta) + k * errorX;
    const double omega = refOmega + k * errorTheta + b * refSpeedIps * sinc * errorY;
    turnRateRadps = -omega;
}

} // namespace autumn