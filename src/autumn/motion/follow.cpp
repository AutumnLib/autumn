#include "autumn/motion/follow.hpp"
#include "autumn/control/velocity_drive.hpp"
#include "autumn/motion/motion_common.hpp"
#include "autumn/motion/motion_math.hpp"
#include "autumn/motion/motion_profiled.hpp"
#include "autumn/motion/path.hpp"

#include "pros/rtos.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <sstream>
#include <string>

namespace autumn {

namespace {

bool shouldExit(const MotionSettings&) { return motionCancelled() || pros::Task::notify_take(true, 0) != 0; }

int closestPathPointIndex(const std::vector<PathPoint>& path, double xIn, double yIn, int startIndex) {
    const int count = static_cast<int>(path.size());
    int best = startIndex < 0 ? 0 : (startIndex >= count ? count - 1 : startIndex);
    double bestDistance = 1e18;
    const int stop = startIndex + 40 < count ? startIndex + 40 : count;
    for (int i = best; i < stop; ++i) {
        const double distance =
            std::hypot(to_inches(path[static_cast<std::size_t>(i)].x) - xIn, to_inches(path[static_cast<std::size_t>(i)].y) - yIn);
        if (distance < bestDistance) {
            bestDistance = distance;
            best = i;
        }
    }
    return best;
}

double circleIntersect(const Pose& p1, const Pose& p2, const Pose& pose, double lookahead) {
    const double dx = to_inches(p2.x) - to_inches(p1.x);
    const double dy = to_inches(p2.y) - to_inches(p1.y);
    const double fx = to_inches(p1.x) - to_inches(pose.x);
    const double fy = to_inches(p1.y) - to_inches(pose.y);
    const double a = dx * dx + dy * dy;
    const double b = 2.0 * (fx * dx + fy * dy);
    const double c = fx * fx + fy * fy - lookahead * lookahead;
    if (a < 1e-9) {
        return -1.0;
    }
    double discriminant = b * b - 4.0 * a * c;
    if (discriminant < 0.0) {
        return -1.0;
    }
    discriminant = std::sqrt(discriminant);
    const double t2 = (-b + discriminant) / (2.0 * a);
    const double t1 = (-b - discriminant) / (2.0 * a);
    if (t2 >= 0.0 && t2 <= 1.0) {
        return t2;
    }
    if (t1 >= 0.0 && t1 <= 1.0) {
        return t1;
    }
    return -1.0;
}

Pose lerpPoint(const Pose& a, const Pose& b, double t) {
    return Pose(to_inches(a.x) + (to_inches(b.x) - to_inches(a.x)) * t,
                to_inches(a.y) + (to_inches(b.y) - to_inches(a.y)) * t);
}

} // namespace

std::vector<PathPoint> parsePathAsset(const asset& pathAsset) {
    std::vector<PathPoint> points;
    if (pathAsset.buf == nullptr || pathAsset.size == 0) {
        return points;
    }

    std::string content(reinterpret_cast<const char*>(pathAsset.buf), pathAsset.size);
    std::istringstream stream(content);
    std::string line;
    while (std::getline(stream, line)) {
        if (!line.empty() && line.back() == '\r') {
            line.pop_back();
        }
        if (line.empty() || line[0] == '#') {
            continue;
        }
        if (line == "endData") {
            break;
        }
        double x = 0.0;
        double y = 0.0;
        double speed = 0.0;
        if (std::sscanf(line.c_str(), "%lf , %lf , %lf", &x, &y, &speed) >= 2 ||
            std::sscanf(line.c_str(), "%lf,%lf,%lf", &x, &y, &speed) >= 2) {
            points.push_back(PathPoint{inches(x), inches(y), ips(speed)});
        }
    }
    return points;
}

void follow(const asset& pathAsset, Length lookahead, Time timeout, bool reversed, FollowParams params,
            MotionSettings settings) {
    const std::vector<PathPoint> path = parsePathAsset(pathAsset);
    if (path.size() < 2 || settings.leftMotors == nullptr || settings.rightMotors == nullptr ||
        settings.poseGetter == nullptr) {
        return;
    }

    const double lookaheadIn = std::max(to_inches(lookahead), 1.0);
    const double maxScale = settings.maxVoltage * std::max(0.05, params.maxLateralSpeed.value());
    std::vector<PathWaypoint> waypoints;
    waypoints.reserve(path.size());
    for (const PathPoint& point : path) {
        waypoints.push_back(PathWaypoint{to_inches(point.x), to_inches(point.y), 1.0});
    }
    const PlannedPath planned = plannedPathFromPolyline(waypoints);
    resetMotionProgress();
    sampleMotionProgress(settings.poseGetter());
    const std::uint32_t start = pros::millis();
    std::uint32_t prevTick = start;
    int closestSampleIndex = 0;
    Pose lastLookahead(path.front().x, path.front().y);
    double prevCommand = 0.0;

    while (!shouldExit(settings)) {
        if (pros::millis() - start > static_cast<std::uint32_t>(to_milliseconds(timeout))) {
            break;
        }

        // LemLib follows a backwards path by pretending the robot faces the other
        // way: the pose heading is rotated 180 deg for the geometry, and the two
        // sides are then swapped and negated. That pair cancels on the drive term
        // but not on the curvature term, which is what keeps the steering correct.
        // The old code rotated the heading without swapping sides, so a curved
        // reversed path drove off with inverted steering.
        const Pose fieldPose = settings.poseGetter();
        sampleMotionProgress(fieldPose);
        Pose pose = fieldPose;
        if (reversed) {
            pose.theta = pose.theta + 180_deg;
        }

        closestSampleIndex =
            closestPathPointIndex(path, to_inches(pose.x), to_inches(pose.y), closestSampleIndex);
        const std::size_t closest = static_cast<std::size_t>(closestSampleIndex);
        const double closestDist =
            std::hypot(to_inches(pose.x) - to_inches(path[closest].x), to_inches(pose.y) - to_inches(path[closest].y));

        if (path[closest].speed.value() == 0.0 && closest + 1 == path.size() &&
            closestDist <= std::max(to_inches(params.earlyExitRange), 0.5)) {
            break;
        }
        if (pose.distance(Pose(path.back().x, path.back().y)) <= params.earlyExitRange) {
            break;
        }

        Pose lookaheadPose = lastLookahead;
        double targetX = 0.0;
        double targetY = 0.0;
        if (lookaheadPathPoint(planned, to_inches(pose.x), to_inches(pose.y), lookaheadIn, closestSampleIndex,
                               targetX, targetY)) {
            lookaheadPose = Pose(inches(targetX), inches(targetY));
        } else {
            const int ahead = closestSampleIndex + static_cast<int>(lookaheadIn) < static_cast<int>(planned.samples.size()) - 1
                                  ? closestSampleIndex + static_cast<int>(lookaheadIn)
                                  : static_cast<int>(planned.samples.size()) - 1;
            const PathSample& aheadSample = planned.samples[static_cast<std::size_t>(ahead)];
            lookaheadPose = Pose(inches(aheadSample.xIn), inches(aheadSample.yIn));
        }
        lastLookahead = lookaheadPose;

        const double curvature = lookaheadCurvature(pose, lookaheadPose);
        double speed = path[closest].speed.value();
        if (std::abs(speed) < 1.0) {
            for (std::size_t i = closest; i-- > 0;) {
                if (std::abs(path[i].speed.value()) >= 1.0) {
                    speed = path[i].speed.value();
                    break;
                }
            }
        }
        // Path files store 0-127 on the same scale LemLib's motor commands use.
        // Convert once into the millivolt command scale the motions run in.
        double power = std::clamp(speed / 127.0, -1.0, 1.0) * maxScale;
        // LemLib slews the target speed against the lateral controller's slew,
        // so a speed drop at a corner is a ramp rather than a step.
        const double slewStep = std::max(settings.lateralSlew, 0.0);
        if (slewStep < 1.0e9 && std::isfinite(slewStep)) {
            power = std::clamp(power, prevCommand - slewStep, prevCommand + slewStep);
        }
        prevCommand = power;
        const double track = std::max(to_inches(settings.trackWidth), 1e-3);
        double left = power * (2.0 + curvature * track) / 2.0;
        double right = power * (2.0 - curvature * track) / 2.0;
        const double peak = std::max(std::abs(left), std::abs(right));
        if (peak > maxScale && peak > 1e-6) {
            left *= maxScale / peak;
            right *= maxScale / peak;
        }
        if (reversed) {
            // Swap sides, then negate both: left output = -right, right = -left.
            driveScaled(*settings.leftMotors, *settings.rightMotors, -(left + right) / 2.0, (left - right) / 2.0,
                        settings.maxVoltage);
        } else {
            driveScaled(*settings.leftMotors, *settings.rightMotors, (left + right) / 2.0, (left - right) / 2.0,
                        settings.maxVoltage);
        }
        pros::Task::delay_until(&prevTick, 10);
    }

    tankDrive(*settings.leftMotors, *settings.rightMotors, 0, 0);
}

void followPlannedRamsete(const PlannedPath& path, Time timeout, bool reversed, bool exitAtEnd, MotionSettings settings) {
    const std::size_t count = path.samples.size();
    if (count < 2 || settings.poseGetter == nullptr || !profiledDriveReady(settings)) {
        return;
    }

    const double direction = reversed ? -1.0 : 1.0;
    const double speed = profileMaxSpeedIps(settings, 0.0);
    resetWheelSpeedEstimates(*settings.leftMotors, *settings.rightMotors, to_inches(settings.wheelDiameter),
                             settings.driveGearRatio);
    const double currentSpeed = 0.0;
    const std::vector<double> speeds =
        planPathSpeeds(path, speed, settings.profileMaxAccelIps2, 120.0, currentSpeed, exitAtEnd ? 0.0 : speed * 0.5, true);
    const std::vector<double> times = planPathTimes(path, speeds);
    const double halfTrack = to_inches(settings.trackWidth) / 2.0;
    std::size_t index = 0;
    const std::uint32_t startMs = pros::millis();
    std::uint32_t prevTick = startMs;

    while (!shouldExit(settings)) {
        if (pros::millis() - startMs > static_cast<std::uint32_t>(to_milliseconds(timeout))) {
            break;
        }
        const double timeSec = (pros::millis() - startMs) / 1000.0;
        while (index + 1 < count - 1 && times[index + 1] <= timeSec) {
            ++index;
        }

        const PathSample& a = path.samples[index];
        const PathSample& b = path.samples[index + 1];
        const double span = times[index + 1] - times[index];
        const double blend = span > 1e-9 ? std::min(std::max((timeSec - times[index]) / span, 0.0), 1.0) : 1.0;
        double refX = a.xIn + (b.xIn - a.xIn) * blend;
        double refY = a.yIn + (b.yIn - a.yIn) * blend;
        double refHeading =
            a.headingDeg + std::remainder(b.headingDeg - a.headingDeg, 360.0) * blend;
        double refSpeed = speeds[index] + (speeds[index + 1] - speeds[index]) * blend;
        double refCurvature = a.curvature + (b.curvature - a.curvature) * blend;
        double refAccel = span > 1e-9 ? (speeds[index + 1] - speeds[index]) / span : 0.0;

        if (timeSec >= times.back()) {
            const PathSample& end = path.samples.back();
            refX = end.xIn;
            refY = end.yIn;
            refHeading = end.headingDeg;
            refSpeed = speeds.back();
            refCurvature = 0.0;
            refAccel = 0.0;
        }

        const Pose pose = settings.poseGetter();
        const double x = to_inches(pose.x);
        const double y = to_inches(pose.y);
        const double heading = to_degrees(pose.theta);
        const PathSample& end = path.samples.back();
        const double endError = std::hypot(end.xIn - x, end.yIn - y);
        const double endHeadingError =
            std::abs(std::remainder(end.headingDeg + (reversed ? 180.0 : 0.0) - heading, 360.0));
        if (timeSec >= times.back() &&
            (!exitAtEnd || (endError < 1.0 && endHeadingError < 2.0) || timeSec > times.back() + 0.3)) {
            break;
        }

        double speedCmd = 0.0;
        double turnRate = 0.0;
        ramsete(x, y, heading, refX, refY, refHeading + (reversed ? 180.0 : 0.0), direction * refSpeed,
                refSpeed * refCurvature, speedCmd, turnRate);
        const double turnSpeed = turnRate * halfTrack;
        driveWheelSpeeds(*settings.leftMotors, *settings.rightMotors, speedCmd + turnSpeed, speedCmd - turnSpeed,
                         direction * refAccel, direction * refAccel, settings);
        pros::Task::delay_until(&prevTick, 10);
    }

    tankDrive(*settings.leftMotors, *settings.rightMotors, 0.0, 0.0);
}

} // namespace autumn
