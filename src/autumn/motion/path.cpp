#include "autumn/motion/path.hpp"

#include <algorithm>
#include <cmath>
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