#include "doctest.h"

#include "autumn/control/feedforward.hpp"
#include "autumn/motion/follow.hpp"
#include "autumn/motion/path.hpp"
#include "autumn/util/asset.hpp"

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

using namespace autumn;

namespace {

double nearestSampleDistance(const PlannedPath& path, double x, double y) {
    double best = 1e9;
    for (const PathSample& sample : path.samples) {
        best = std::min(best, std::hypot(sample.xIn - x, sample.yIn - y));
    }
    return best;
}

void checkProfile(const char* name, double distance, double maxSpeed, double maxAccel, double v0, double v1) {
    const MotionProfile profile = makeMotionProfile(distance, maxSpeed, maxAccel, v0, v1);
    double position = 0.0;
    double lastSpeed = 0.0;
    double x = 0.0;
    double v = 0.0;
    double a = 0.0;
    motionProfileAt(profile, 0.0, x, lastSpeed, a);
    const double dt = 0.0005;
    bool limitsOk = true;
    for (double t = dt; t <= profile.totalTimeSec + 1e-9; t += dt) {
        motionProfileAt(profile, t, x, v, a);
        position += (lastSpeed + v) / 2.0 * dt;
        if (std::abs(v) > profile.maxSpeedIps + 1e-6) {
            limitsOk = false;
        }
        if (std::abs(v - lastSpeed) / dt > profile.maxAccelIps2 * 1.001 + 1e-6) {
            limitsOk = false;
        }
        lastSpeed = v;
    }
    double endX = 0.0;
    double endV = 0.0;
    motionProfileAt(profile, profile.totalTimeSec + 1.0, endX, endV, a);
    CHECK(std::abs(endX - distance) < 1e-9);
    CHECK(std::abs(position - distance) < 0.02);
    CHECK(limitsOk);
    (void)name;
}

// RW feedforwardVolts order: kS, kV, kA — Autumn Feedforward is kV, kA, kS.
double feedforwardVoltsRw(double speed, double accel, double kS, double kV, double kA) {
    return Feedforward(kV, kA, kS).calculate(speed, accel);
}

std::string jerryioExport(double slowLastIn, double slowSpeed, bool crlf, const char* indent) {
    std::vector<PathWaypoint> points;
    for (double s = 0.0; s < 24.0; s += 2.0) {
        points.push_back(PathWaypoint{0.0, s, 100.0});
    }
    const double arc = 24.0 * M_PI / 2.0;
    for (double s = 0.0; s < arc; s += 2.0) {
        points.push_back(PathWaypoint{24.0 - 24.0 * std::cos(s / 24.0), 24.0 + 24.0 * std::sin(s / 24.0), 100.0});
    }
    points.push_back(PathWaypoint{24.0, 48.0, 100.0});
    points.push_back(PathWaypoint{24.0, 48.0, 100.0});
    const std::size_t n = points.size();
    double toEnd = 0.0;
    for (std::size_t i = n - 2; i > 0; --i) {
        toEnd += std::hypot(points[i].xIn - points[i - 1].xIn, points[i].yIn - points[i - 1].yIn);
        if (toEnd <= slowLastIn) {
            points[i - 1].speedLimit = slowSpeed;
        }
    }
    points[n - 2].speedLimit = 0.0;
    for (std::size_t i = n - 2; i > 0; --i) {
        const double ramp =
            std::sqrt(points[i].speedLimit * points[i].speedLimit +
                      2.0 * 127.0 * std::hypot(points[i].xIn - points[i - 1].xIn, points[i].yIn - points[i - 1].yIn));
        points[i - 1].speedLimit = std::max(std::min(points[i - 1].speedLimit, ramp), 20.0);
    }
    const char* eol = crlf ? "\r\n" : "\n";
    std::string text;
    char line[128];
    for (std::size_t i = 0; i < n; ++i) {
        std::snprintf(line, sizeof(line), "%s%.3f, %.3f, %.3f%s", indent, points[i].xIn, points[i].yIn,
                      points[i].speedLimit, eol);
        text += line;
    }
    std::snprintf(line, sizeof(line), "%s44.000, 48.000, 0%s%sendData%s%s127%s%s100%s%s200%s", indent, eol, indent, eol,
                  indent, eol, indent, eol, indent, eol);
    text += line;
    std::snprintf(line, sizeof(line), "%s0, 0, 0, 8, 0, 16, 0, 24%s%s#PATH.JERRYIO-DATA {\"appVersion\":\"0.11.0\"}%s",
                  indent, eol, indent, eol);
    text += line;
    return text;
}

} // namespace

TEST_CASE("golden path suite: motion profiles match RW c85557e") {
    checkProfile("trapezoid 48 in", 48.0, 60.0, 120.0, 0.0, 0.0);
    checkProfile("triangle 10 in", 10.0, 60.0, 120.0, 0.0, 0.0);
    checkProfile("backward 30 in", -30.0, 60.0, 120.0, 0.0, 0.0);
    checkProfile("chained 24 in", 24.0, 60.0, 120.0, 30.0, 30.0);
    checkProfile("can't stop in 2 in", 2.0, 60.0, 120.0, 60.0, 0.0);
    checkProfile("can't reach end speed", 3.0, 60.0, 120.0, 0.0, 60.0);
    checkProfile("turn 90 deg", 90.0, 300.0, 600.0, 0.0, 0.0);

    const MotionProfile profile = makeMotionProfile(48.0, 60.0, 120.0);
    CHECK(profile.peakSpeedIps == doctest::Approx(60.0));
    CHECK(profile.accelTimeSec == doctest::Approx(0.5));
    CHECK(profile.totalTimeSec == doctest::Approx(1.3));

    const MotionProfile tri = makeMotionProfile(10.0, 60.0, 120.0);
    CHECK(tri.peakSpeedIps == doctest::Approx(std::sqrt(1200.0)).epsilon(1e-6));
    CHECK(tri.cruiseTimeSec == doctest::Approx(0.0));

    const MotionProfile chained = makeMotionProfile(2.0, 60.0, 120.0, 60.0, 0.0);
    CHECK(chained.endSpeedIps == doctest::Approx(std::sqrt(3600.0 - 480.0)).epsilon(1e-6));
}

TEST_CASE("golden path suite: paths and speed plans match RW c85557e") {
    const PlannedPath straight =
        plannedPathFromWaypoints({PathWaypoint{0.0, 0.0}, PathWaypoint{0.0, 48.0}});
    CHECK(straight.lengthIn == doctest::Approx(48.0).epsilon(0.05));
    CHECK(straight.samples.size() >= 48);
    CHECK(straight.samples.size() <= 50);

    bool flat = true;
    for (const PathSample& sample : straight.samples) {
        if (std::abs(sample.curvature) > 1e-6 || std::abs(std::remainder(sample.headingDeg, 360.0)) > 1e-6) {
            flat = false;
        }
    }
    CHECK(flat);
    CHECK(straight.samples.back().xIn == doctest::Approx(0.0).epsilon(1e-9));
    CHECK(straight.samples.back().yIn == doctest::Approx(48.0).epsilon(1e-9));

    std::vector<PathWaypoint> arc;
    for (int deg = 0; deg <= 90; deg += 15) {
        const double angle = deg * M_PI / 180.0;
        arc.push_back(PathWaypoint{24.0 - 24.0 * std::cos(angle), 24.0 * std::sin(angle)});
    }
    const PlannedPath circle = plannedPathFromWaypoints(arc);
    for (std::size_t i = 0; i < arc.size(); ++i) {
        CHECK(nearestSampleDistance(circle, arc[i].xIn, arc[i].yIn) < 0.6);
    }
    CHECK(circle.lengthIn == doctest::Approx(24.0 * M_PI / 2.0).epsilon(0.6));
    const double midCurvature = circle.samples[circle.samples.size() / 2].curvature;
    CHECK(midCurvature == doctest::Approx(1.0 / 24.0).epsilon(0.006));

    bool spacingOk = true;
    for (std::size_t i = 1; i + 1 < circle.samples.size(); ++i) {
        const double gap = circle.samples[i].distanceIn - circle.samples[i - 1].distanceIn;
        if (gap < 0.95 || gap > 1.05) {
            spacingOk = false;
        }
    }
    CHECK(spacingOk);

    const PlannedPath drawn =
        plannedPathFromJerryIO("0, 0, 127\n0, 12, 127\n0, 24, 64\nendData\n200\n#PATH.JERRYIO-DATA {}\n");
    CHECK(drawn.lengthIn == doctest::Approx(24.0).epsilon(0.05));
    CHECK(drawn.samples.back().speedLimit == doctest::Approx(64.0 / 127.0).epsilon(1e-6));

    const double arcLength = 24.0 * M_PI / 2.0;
    const PlannedPath exported = plannedPathFromJerryIO(jerryioExport(0.0, 100.0, false, "").c_str());
    const PathSample& end = exported.samples.back();
    CHECK(end.xIn == doctest::Approx(24.0).epsilon(0.01));
    CHECK(end.yIn == doctest::Approx(48.0).epsilon(0.01));
    CHECK(exported.lengthIn == doctest::Approx(24.0 + arcLength).epsilon(0.3));
    CHECK(end.speedLimit == doctest::Approx(100.0 / 127.0).epsilon(1e-6));

    double midArc = 0.0;
    for (const PathSample& sample : exported.samples) {
        if (std::abs(sample.distanceIn - (24.0 + arcLength / 2.0)) < 0.5) {
            midArc = sample.curvature;
        }
    }
    CHECK(midArc == doctest::Approx(1.0 / 24.0).epsilon(0.003));

    const PlannedPath pasted = plannedPathFromJerryIO(jerryioExport(0.0, 100.0, true, "    ").c_str());
    CHECK(pasted.samples.size() == exported.samples.size());
    CHECK(pasted.lengthIn == doctest::Approx(exported.lengthIn).epsilon(1e-9));

    const PlannedPath slowEnd = plannedPathFromJerryIO(jerryioExport(12.0, 40.0, false, "").c_str());
    CHECK(slowEnd.samples.back().speedLimit == doctest::Approx(40.0 / 127.0).epsilon(1e-6));
    CHECK(slowEnd.samples[5].speedLimit == doctest::Approx(100.0 / 127.0).epsilon(1e-6));

    const std::vector<double> speeds = planPathSpeeds(straight, 60.0, 120.0, 120.0, 0.0, 0.0, true);
    bool accelOk = true;
    double top = 0.0;
    for (std::size_t i = 1; i < speeds.size(); ++i) {
        const double gap = straight.samples[i].distanceIn - straight.samples[i - 1].distanceIn;
        if (std::abs(speeds[i] * speeds[i] - speeds[i - 1] * speeds[i - 1]) > 2.0 * 120.0 * gap + 1e-6) {
            accelOk = false;
        }
        top = std::max(top, speeds[i]);
    }
    CHECK(speeds.front() == doctest::Approx(0.0));
    CHECK(speeds.back() == doctest::Approx(0.0));
    CHECK(accelOk);
    CHECK(top <= 60.0 + 1e-9);

    const std::vector<double> times = planPathTimes(straight, speeds);
    const MotionProfile same = makeMotionProfile(48.0, 60.0, 120.0);
    CHECK(times.back() == doctest::Approx(same.totalTimeSec).epsilon(0.12));

    const std::vector<double> curveSpeeds = planPathSpeeds(circle, 80.0, 120.0, 120.0, 0.0, 0.0, false);
    double curveTop = 0.0;
    for (std::size_t i = 3; i + 3 < curveSpeeds.size(); ++i) {
        curveTop = std::max(curveTop, curveSpeeds[i]);
    }
    CHECK(curveTop < std::sqrt(120.0 * 24.0) * 1.1);
}

TEST_CASE("golden path suite: following math matches RW c85557e") {
    const PlannedPath straight =
        plannedPathFromWaypoints({PathWaypoint{0.0, 0.0}, PathWaypoint{0.0, 48.0}});

    CHECK(closestPathSample(straight, 1.0, 10.0, 0) == 10);

    double targetX = 0.0;
    double targetY = 0.0;
    CHECK(lookaheadPathPoint(straight, 1.0, 10.0, 12.0, 10, targetX, targetY));
    CHECK(targetX == doctest::Approx(0.0).epsilon(1e-6));
    CHECK(targetY == doctest::Approx(10.0 + std::sqrt(143.0)).epsilon(0.01));

    const double k = curvatureToPoint(1.0, 10.0, 0.0, targetX, targetY);
    CHECK(k < 0.0);
    CHECK(k == doctest::Approx(-2.0 / 144.0).epsilon(1e-4));

    CHECK(lookaheadPathPoint(straight, 0.0, 40.0, 12.0, 40, targetX, targetY));
    CHECK(targetX == doctest::Approx(0.0).epsilon(1e-9));
    CHECK(targetY == doctest::Approx(52.0).epsilon(1e-9));

    CHECK(lookaheadPathPoint(straight, 1.0, 44.0, 12.0, 44, targetX, targetY));
    CHECK(targetX == doctest::Approx(0.0).epsilon(1e-9));
    CHECK(std::abs((targetX - 1.0) * (targetX - 1.0) + (targetY - 44.0) * (targetY - 44.0) - 144.0) < 1e-6);
    CHECK(targetY > 48.0);

    double speed = 0.0;
    double turn = 0.0;
    ramsete(0.0, 10.0, 0.0, 0.0, 10.0, 0.0, 40.0, 0.2, speed, turn);
    CHECK(speed == doctest::Approx(40.0));
    CHECK(turn == doctest::Approx(0.2));

    ramsete(2.0, 10.0, 0.0, 0.0, 10.0, 0.0, 40.0, 0.0, speed, turn);
    CHECK(turn < 0.0);

    ramsete(0.0, 6.0, 0.0, 0.0, 10.0, 0.0, 40.0, 0.0, speed, turn);
    CHECK(speed > 40.0);

    ramsete(0.0, 10.0, 10.0, 0.0, 10.0, 0.0, 40.0, 0.0, speed, turn);
    CHECK(turn < 0.0);

    ramsete(-2.0, 10.0, 180.0, 0.0, 10.0, 180.0, -40.0, 0.0, speed, turn);
    CHECK(turn > 0.0);

    const double volts = feedforwardVoltsRw(50.0, 0.0, 0.5, 0.18, 0.03);
    CHECK(volts == doctest::Approx(0.5 + 9.0).epsilon(1e-9));
    CHECK(feedforwardVoltsRw(-50.0, -100.0, 0.5, 0.18, 0.03) < 0.0);
}

TEST_CASE("path pipeline: parse keeps column 3 raw and one parser feeds jerryio") {
    const std::string body = "0, 0, 80\n0, 24, 64\nendData\n";
    asset pathAsset{reinterpret_cast<std::uint8_t*>(const_cast<char*>(body.data())), body.size()};
    const ParsedPath parsed = parsePathAsset(pathAsset);
    CHECK(parsed.column3Unit == PathColumn3Unit::Raw);
    CHECK(parsed.knots.size() == 2);
    CHECK(parsed.knots[0].column3 == doctest::Approx(80.0));
    CHECK(parsed.knots[1].column3 == doctest::Approx(64.0));

    ParsedPath tagged = parsed;
    setPathColumn3Unit(tagged, PathColumn3Unit::Command0127);
    const std::vector<PathWaypoint> commandWaypoints = waypointsFromParsed(tagged);
    CHECK(commandWaypoints[0].speedLimit == doctest::Approx(1.0));

    setPathColumn3Unit(tagged, PathColumn3Unit::FractionCap);
    const std::vector<PathWaypoint> capWaypoints = waypointsFromParsed(tagged);
    CHECK(capWaypoints[0].speedLimit == doctest::Approx(80.0 / 127.0).epsilon(1e-6));
    CHECK(column3FractionCap(1.0) == doctest::Approx(0.05));

    const ParsedPath jerry = parsePathText("0, 0, 127\n0, 12, 127\n0, 24, 64\nendData\n200\n100\n", 127.0);
    CHECK(jerry.knots.size() == 3);
    CHECK(jerry.knots.back().column3 == doctest::Approx(64.0));
    CHECK(jerry.decelRate == doctest::Approx(200.0));
    CHECK(jerry.topSpeed == doctest::Approx(100.0));
}

TEST_CASE("path pipeline: polyline resample fills heading and curvature") {
    std::vector<PathWaypoint> knots;
    knots.push_back(PathWaypoint{0.0, 0.0, 1.0});
    knots.push_back(PathWaypoint{0.0, 24.0, 1.0});
    knots.push_back(PathWaypoint{24.0, 24.0, 1.0});

    const PlannedPath raw = plannedPathFromPolyline(knots);
    CHECK(raw.samples.size() == knots.size());
    CHECK(raw.samples[1].curvature == doctest::Approx(0.0));
    CHECK(raw.samples[1].headingDeg == doctest::Approx(45.0).epsilon(1.0));

    const PlannedPath resampled = plannedPathFromPolylineResampled(knots);
    CHECK(resampled.samples.size() > knots.size());
    CHECK(resampled.lengthIn == doctest::Approx(48.0).epsilon(0.05));
    bool spacingOk = true;
    for (std::size_t i = 1; i + 1 < resampled.samples.size(); ++i) {
        const double gap = resampled.samples[i].distanceIn - resampled.samples[i - 1].distanceIn;
        if (gap < 0.95 || gap > 1.05) {
            spacingOk = false;
        }
    }
    CHECK(spacingOk);

    bool headingFilled = false;
    bool curvatureFilled = false;
    for (const PathSample& sample : resampled.samples) {
        if (std::abs(sample.headingDeg) > 1.0) {
            headingFilled = true;
        }
        if (std::abs(sample.curvature) > 1e-4) {
            curvatureFilled = true;
        }
    }
    CHECK(headingFilled);
    CHECK(curvatureFilled);

    CHECK(closestPathSample(resampled, 0.2, 10.0, 0) == 10);
    double targetX = 0.0;
    double targetY = 0.0;
    CHECK(lookaheadPathPoint(resampled, 0.0, 10.0, 8.0, 10, targetX, targetY));
}

TEST_CASE("path pipeline: planPath builds speeds and times once") {
    const PlannedPath straight =
        plannedPathFromWaypoints({PathWaypoint{0.0, 0.0}, PathWaypoint{0.0, 48.0}});
    const PathPlan plan = planPath(straight, 60.0, 120.0, 120.0, 0.0, 0.0, true);
    CHECK(plan.speedsIps.size() == straight.samples.size());
    CHECK(plan.timesSec.size() == straight.samples.size());
    CHECK(plan.speedsIps.front() == doctest::Approx(0.0));
    CHECK(plan.speedsIps.back() == doctest::Approx(0.0));
    CHECK(plan.timesSec.back() > 0.0);
}