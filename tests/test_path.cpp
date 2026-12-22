#include "doctest.h"

#include "autumn/motion/path.hpp"

#include <cmath>

using namespace autumn;

namespace {

double nearestSampleDistance(const PlannedPath& path, double x, double y) {
    double best = 1e9;
    for (const PathSample& sample : path.samples) {
        best = std::min(best, std::hypot(sample.xIn - x, sample.yIn - y));
    }
    return best;
}

} // namespace

TEST_CASE("plannedPathFromWaypoints straight line matches RW length and samples") {
    const PlannedPath straight =
        plannedPathFromWaypoints({PathWaypoint{0, 0}, PathWaypoint{0, 48}});
    CHECK(straight.lengthIn == doctest::Approx(48.0).epsilon(0.05));
    CHECK(straight.samples.size() >= 48);
    CHECK(straight.samples.size() <= 50);

    bool flat = true;
    for (const PathSample& sample : straight.samples) {
        if (std::abs(sample.curvature) > 1e-6 ||
            std::abs(std::remainder(sample.headingDeg, 360.0)) > 1e-6) {
            flat = false;
        }
    }
    CHECK(flat);
    CHECK(straight.samples.back().xIn == doctest::Approx(0.0).epsilon(1e-9));
    CHECK(straight.samples.back().yIn == doctest::Approx(48.0).epsilon(1e-9));
}

TEST_CASE("plannedPathFromWaypoints quarter circle curvature matches RW") {
    std::vector<PathWaypoint> arc;
    for (int deg = 0; deg <= 90; deg += 15) {
        const double angle = deg * M_PI / 180.0;
        arc.push_back(PathWaypoint{24.0 - 24.0 * std::cos(angle), 24.0 * std::sin(angle)});
    }
    const PlannedPath circle = plannedPathFromWaypoints(arc);
    for (const PathWaypoint& waypoint : arc) {
        CHECK(nearestSampleDistance(circle, waypoint.xIn, waypoint.yIn) < 0.6);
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
}

TEST_CASE("planPathSpeeds on straight path respects accel and terminal speeds") {
    const PlannedPath straight =
        plannedPathFromWaypoints({PathWaypoint{0, 0}, PathWaypoint{0, 48}});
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
}

TEST_CASE("ramsete matches RW reference behavior") {
    double speed = 0.0;
    double turn = 0.0;
    ramsete(0.0, 10.0, 0.0, 0.0, 10.0, 0.0, 40.0, 0.2, speed, turn);
    CHECK(speed == doctest::Approx(40.0));
    CHECK(turn == doctest::Approx(0.2));

    ramsete(2.0, 10.0, 0.0, 0.0, 10.0, 0.0, 40.0, 0.0, speed, turn);
    CHECK(turn < 0.0);

    ramsete(0.0, 6.0, 0.0, 0.0, 10.0, 0.0, 40.0, 0.0, speed, turn);
    CHECK(speed > 40.0);
}

TEST_CASE("closestPathSample and lookaheadPathPoint match RW straight path") {
    const PlannedPath straight =
        plannedPathFromWaypoints({PathWaypoint{0, 0}, PathWaypoint{0, 48}});
    CHECK(closestPathSample(straight, 1.0, 10.0, 0) == 10);

    double targetX = 0.0;
    double targetY = 0.0;
    CHECK(lookaheadPathPoint(straight, 1.0, 10.0, 12.0, 10, targetX, targetY));
    CHECK(targetX == doctest::Approx(0.0).epsilon(1e-6));
    CHECK(targetY == doctest::Approx(10.0 + std::sqrt(143.0)).epsilon(0.01));

    CHECK(lookaheadPathPoint(straight, 0.0, 40.0, 12.0, 40, targetX, targetY));
    CHECK(targetX == doctest::Approx(0.0).epsilon(1e-9));
    CHECK(targetY == doctest::Approx(52.0).epsilon(1e-9));
}