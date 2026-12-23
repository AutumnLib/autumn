#include "autumn/motion/follow.hpp"
#include "autumn/control/velocity_drive.hpp"
#include "autumn/motion/motion_common.hpp"
#include "autumn/motion/motion_drive_sink.hpp"
#include "autumn/motion/motion_math.hpp"
#include "autumn/motion/motion_profiled.hpp"
#include "autumn/motion/path.hpp"

#include "pros/rtos.hpp"

#include <algorithm>
#include <cmath>
#include <string>

namespace autumn {

namespace {

bool shouldExit(const MotionSettings&) { return motionCancelled() || pros::Task::notify_take(true, 0) != 0; }

} // namespace

ParsedPath parsePathAsset(const asset& pathAsset) {
    if (pathAsset.buf == nullptr || pathAsset.size == 0) {
        return ParsedPath{};
    }
    const std::string content(reinterpret_cast<const char*>(pathAsset.buf), pathAsset.size);
    return parsePathText(content.c_str(), 0.0);
}

void followPursuit(const PlannedPath& path, const std::vector<double>& commands, Length lookahead, Time timeout,
                   bool reversed, FollowParams params, MotionSettings settings) {
    if (path.samples.size() < 2 || commands.size() != path.samples.size() || settings.drivetrain == nullptr ||
        settings.poseGetter == nullptr) {
        return;
    }

    const double lookaheadIn = std::max(to_inches(lookahead), 1.0);
    const double maxScale = settings.maxVoltage * std::max(0.05, params.maxLateralSpeed.value());
    resetMotionProgress();
    sampleMotionProgress(settings.poseGetter());
    const std::uint32_t start = pros::millis();
    std::uint32_t prevTick = start;
    int closestSampleIndex = 0;
    Pose lastLookahead(inches(path.samples.front().xIn), inches(path.samples.front().yIn));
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
            closestPathSample(path, to_inches(pose.x), to_inches(pose.y), closestSampleIndex);
        const std::size_t closest = static_cast<std::size_t>(closestSampleIndex);
        const PathSample& closestSample = path.samples[closest];
        const double closestDist =
            std::hypot(to_inches(pose.x) - closestSample.xIn, to_inches(pose.y) - closestSample.yIn);

        if (commands[closest] == 0.0 && closest + 1 == path.samples.size() &&
            closestDist <= std::max(to_inches(params.earlyExitRange), 0.5)) {
            break;
        }
        const PathSample& end = path.samples.back();
        if (pose.distance(Pose(inches(end.xIn), inches(end.yIn))) <= params.earlyExitRange) {
            break;
        }

        Pose lookaheadPose = lastLookahead;
        double targetX = 0.0;
        double targetY = 0.0;
        if (lookaheadPathPoint(path, to_inches(pose.x), to_inches(pose.y), lookaheadIn, closestSampleIndex, targetX,
                               targetY)) {
            lookaheadPose = Pose(inches(targetX), inches(targetY));
        } else {
            const int ahead = closestSampleIndex + static_cast<int>(lookaheadIn) < static_cast<int>(path.samples.size()) - 1
                                  ? closestSampleIndex + static_cast<int>(lookaheadIn)
                                  : static_cast<int>(path.samples.size()) - 1;
            const PathSample& aheadSample = path.samples[static_cast<std::size_t>(ahead)];
            lookaheadPose = Pose(inches(aheadSample.xIn), inches(aheadSample.yIn));
        }
        lastLookahead = lookaheadPose;

        const double curvature = lookaheadCurvature(pose, lookaheadPose);
        double speed = commands[closest];
        if (std::abs(speed) < 1.0) {
            for (std::size_t i = closest; i-- > 0;) {
                if (std::abs(commands[i]) >= 1.0) {
                    speed = commands[i];
                    break;
                }
            }
        }
        // Path files store 0-127 on the same scale LemLib's motor commands use.
        // Convert once into the millivolt command scale the motions run in.
        double power = std::clamp(speed / 127.0, -1.0, 1.0) * maxScale;
        // Pursuit has no RAMSETE heading term. Slow the forward command when the
        // nose is off the path tangent. Column 3 stays a 0-127 command.
        const double headingError =
            std::remainder(closestSample.headingDeg - to_degrees(pose.theta), 360.0);
        power *= pursuitHeadingSpeedScale(headingError);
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
            driveScaledDrivetrain(*settings.drivetrain, -(left + right) / 2.0, (left - right) / 2.0,
                                  settings.maxVoltage);
        } else {
            driveScaledDrivetrain(*settings.drivetrain, (left + right) / 2.0, (left - right) / 2.0,
                                  settings.maxVoltage);
        }
        pros::Task::delay_until(&prevTick, 10);
    }

    stopMotionDrivetrain(settings);
}

void follow(const asset& pathAsset, Length lookahead, Time timeout, bool reversed, FollowParams params,
            MotionSettings settings) {
    ParsedPath parsed = parsePathAsset(pathAsset);
    if (parsed.knots.size() < 2 || settings.drivetrain == nullptr || settings.poseGetter == nullptr) {
        return;
    }

    setPathColumn3Unit(parsed, PathColumn3Unit::Command0127);
    const std::vector<PathWaypoint> waypoints = waypointsFromParsed(parsed);
    const PlannedPath planned = plannedPathFromPolyline(waypoints);
    const std::vector<double> commands = pursuitCommandsFromParsed(parsed, planned);
    followPursuit(planned, commands, lookahead, timeout, reversed, params, settings);
}

double pursuitHeadingSpeedScale(double headingErrorDeg) {
    const double cosine = std::cos(headingErrorDeg * M_PI / 180.0);
    return std::max(0.15, cosine);
}

void followPlannedPursuit(const PlannedPath& path, const PathPlan& plan, Length lookahead, Time timeout, bool reversed,
                          bool exitAtEnd, MotionSettings settings) {
    const std::size_t count = path.samples.size();
    if (count < 2 || plan.speedsIps.size() != count || settings.poseGetter == nullptr) {
        return;
    }
    if (!requireProfiledDrive(settings, "followPlannedPursuit")) {
        return;
    }

    if (settings.leftMotors != nullptr && settings.rightMotors != nullptr) {
        resetWheelSpeedEstimates(*settings.leftMotors, *settings.rightMotors, to_inches(settings.wheelDiameter),
                                 settings.driveGearRatio);
    }

    const double lookaheadIn = std::max(to_inches(lookahead), 1.0);
    const double direction = reversed ? -1.0 : 1.0;
    const double halfTrack = to_inches(settings.trackWidth) / 2.0;
    const double maxAccel = std::max(settings.profileMaxAccelIps2, 1.0);
    resetMotionProgress();
    sampleMotionProgress(settings.poseGetter());

    int closestSampleIndex = 0;
    double command = 0.0;
    const std::uint32_t startMs = pros::millis();
    std::uint32_t prevTick = startMs;
    double lastTimeSec = 0.0;

    while (!shouldExit(settings)) {
        if (pros::millis() - startMs > static_cast<std::uint32_t>(to_milliseconds(timeout))) {
            break;
        }
        const double timeSec = (pros::millis() - startMs) / 1000.0;
        const double dt = std::max(timeSec - lastTimeSec, 0.001);
        lastTimeSec = timeSec;

        const Pose fieldPose = settings.poseGetter();
        sampleMotionProgress(fieldPose);
        const double x = to_inches(fieldPose.x);
        const double y = to_inches(fieldPose.y);
        const double travelHeading = to_degrees(fieldPose.theta) + (reversed ? 180.0 : 0.0);

        closestSampleIndex = closestPathSample(path, x, y, closestSampleIndex);
        const std::size_t closest = static_cast<std::size_t>(closestSampleIndex);
        const PathSample& end = path.samples.back();
        const double endError = std::hypot(end.xIn - x, end.yIn - y);
        const double pastEnd = (x - end.xIn) * std::sin(end.headingDeg * M_PI / 180.0) +
                               (y - end.yIn) * std::cos(end.headingDeg * M_PI / 180.0);
        if (closest + 3 >= count && (endError < 1.0 || pastEnd > 0.0)) {
            break;
        }

        double targetX = 0.0;
        double targetY = 0.0;
        if (!lookaheadPathPoint(path, x, y, lookaheadIn, closestSampleIndex, targetX, targetY)) {
            const int ahead = closestSampleIndex + static_cast<int>(lookaheadIn) < static_cast<int>(count) - 1
                                  ? closestSampleIndex + static_cast<int>(lookaheadIn)
                                  : static_cast<int>(count) - 1;
            const PathSample& aheadSample = path.samples[static_cast<std::size_t>(ahead)];
            targetX = aheadSample.xIn;
            targetY = aheadSample.yIn;
        }

        const double curvature = curvatureToPoint(x, y, travelHeading, targetX, targetY);
        const PathSample& closestSample = path.samples[closest];
        const double headingError = std::remainder(closestSample.headingDeg - travelHeading, 360.0);
        double plannedSpeed = plan.speedsIps[closest] * pursuitHeadingSpeedScale(headingError);

        double accel = 0.0;
        if (plannedSpeed > command) {
            command = std::min(plannedSpeed, command + maxAccel * dt);
            accel = maxAccel;
        } else {
            command = plannedSpeed;
        }
        command = std::max(command, exitAtEnd ? 4.0 : 0.0);

        const double outside = curvature * halfTrack * (reversed ? -1.0 : 1.0);
        const double v = direction * command;
        driveWheelSpeedsDrivetrain(settings, v * (1.0 + outside), v * (1.0 - outside), direction * accel * (1.0 + outside),
                                   direction * accel * (1.0 - outside));
        pros::Task::delay_until(&prevTick, 10);
    }

    if (exitAtEnd) {
        stopMotionDrivetrain(settings);
    }
}

void followPath(const asset& pathAsset, Time timeout, bool reversed, PathFollowParams params, MotionSettings settings) {
    if (!requireProfiledDrive(settings, "followPath")) {
        return;
    }

    ParsedPath parsed = parsePathAsset(pathAsset);
    if (parsed.knots.size() < 2 || settings.poseGetter == nullptr) {
        return;
    }

    setPathColumn3Unit(parsed, PathColumn3Unit::FractionCap);
    const std::vector<PathWaypoint> waypoints = waypointsFromParsed(parsed);
    const PlannedPath planned = params.geometry == PathGeometry::CatmullRom ? plannedPathFromWaypoints(waypoints)
                                                                            : plannedPathFromPolylineResampled(waypoints);
    if (planned.samples.size() < 2) {
        return;
    }

    const double maxSpeed = profileMaxSpeedIps(settings, params.maxSpeedIps);
    const double maxAccel = std::max(settings.profileMaxAccelIps2, 1.0);
    const double maxLateral = params.maxLateralAccelIps2 > 0.0 ? params.maxLateralAccelIps2 : 120.0;
    const bool ramsete = params.tracker == PathTracker::Ramsete;
    const double endSpeed = params.exitAtEnd ? 0.0 : maxSpeed * 0.5;
    const PathPlan plan = planPath(planned, maxSpeed, maxAccel, maxLateral, 0.0, endSpeed, ramsete);

    if (ramsete) {
        followPlannedRamsete(planned, plan, timeout, reversed, params.exitAtEnd, settings);
        return;
    }
    followPlannedPursuit(planned, plan, params.lookahead, timeout, reversed, params.exitAtEnd, settings);
}

void followPlannedRamsete(const PlannedPath& path, const PathPlan& plan, Time timeout, bool reversed, bool exitAtEnd,
                          MotionSettings settings) {
    const std::size_t count = path.samples.size();
    if (count < 2 || plan.speedsIps.size() != count || plan.timesSec.size() != count ||
        settings.poseGetter == nullptr) {
        return;
    }
    if (!requireProfiledDrive(settings, "followPlannedRamsete")) {
        return;
    }

    const double direction = reversed ? -1.0 : 1.0;
    resetWheelSpeedEstimates(*settings.leftMotors, *settings.rightMotors, to_inches(settings.wheelDiameter),
                             settings.driveGearRatio);
    const std::vector<double>& speeds = plan.speedsIps;
    const std::vector<double>& times = plan.timesSec;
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
            const PathSample& pathEnd = path.samples.back();
            refX = pathEnd.xIn;
            refY = pathEnd.yIn;
            refHeading = pathEnd.headingDeg;
            refSpeed = speeds.back();
            refCurvature = 0.0;
            refAccel = 0.0;
        }

        const Pose pose = settings.poseGetter();
        const double x = to_inches(pose.x);
        const double y = to_inches(pose.y);
        const double heading = to_degrees(pose.theta);
        const PathSample& pathEnd = path.samples.back();
        const double endError = std::hypot(pathEnd.xIn - x, pathEnd.yIn - y);
        const double endHeadingError =
            std::abs(std::remainder(pathEnd.headingDeg + (reversed ? 180.0 : 0.0) - heading, 360.0));
        if (timeSec >= times.back() &&
            (!exitAtEnd || (endError < 1.0 && endHeadingError < 2.0) || timeSec > times.back() + 0.3)) {
            break;
        }

        double speedCmd = 0.0;
        double turnRate = 0.0;
        ramsete(x, y, heading, refX, refY, refHeading + (reversed ? 180.0 : 0.0), direction * refSpeed,
                refSpeed * refCurvature, speedCmd, turnRate);
        const double turnSpeed = turnRate * halfTrack;
        driveWheelSpeedsDrivetrain(settings, speedCmd + turnSpeed, speedCmd - turnSpeed, direction * refAccel,
                                   direction * refAccel);
        pros::Task::delay_until(&prevTick, 10);
    }

    stopMotionDrivetrain(settings);
}

} // namespace autumn
