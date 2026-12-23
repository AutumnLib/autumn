#include "autumn/motion/motion_profiled.hpp"

#include "autumn/control/velocity_drive.hpp"
#include "autumn/logging/error_codes.hpp"
#include "autumn/motion/follow.hpp"
#include "autumn/motion/motion_drive_sink.hpp"
#include "autumn/motion/motion_math.hpp"
#include "autumn/motion/path.hpp"

#include "pros/rtos.hpp"

#include <algorithm>
#include <cmath>
#include <string>

namespace autumn {

bool profiledDriveReady(const MotionSettings& settings) {
    return settings.drivetrain != nullptr && settings.profiledVelocityDriveReady &&
           settings.driveFeedforward != nullptr && settings.leftVelocityPid != nullptr &&
           settings.rightVelocityPid != nullptr;
}

bool requireProfiledDrive(const MotionSettings& settings, const char* motionName) {
    if (settings.drivetrain == nullptr) {
        reportError(ErrorCode::UnsupportedConfig,
                    std::string(motionName) + ": MotionSettings has no IDrivetrain; cannot run profiled output");
        return false;
    }
    if (!settings.profiledVelocityDriveReady || settings.driveFeedforward == nullptr ||
        settings.leftVelocityPid == nullptr || settings.rightVelocityPid == nullptr) {
        reportError(ErrorCode::UnsupportedConfig,
                    std::string(motionName) + ": velocity loop not ready; call Chassis::setProfiledDrive first");
        return false;
    }
    return true;
}

double profileMaxSpeedIps(const MotionSettings& settings, double requestedIps) {
    if (requestedIps > 0.0) {
        return requestedIps;
    }
    if (settings.profileMaxSpeedIps > 0.0) {
        return settings.profileMaxSpeedIps;
    }
    const Feedforward& ff = *settings.driveFeedforward;
    if (ff.kV() > 1e-9) {
        return std::max(0.0, (settings.maxVoltage - ff.kS()) / ff.kV() * 0.8);
    }
    return 48.0;
}

void moveToPointProfiled(Pose target, Time timeout, MoveToPointParams params, MotionSettings settings) {
    if (settings.poseGetter == nullptr || !requireProfiledDrive(settings, "moveToPointProfiled")) {
        return;
    }

    const Pose initial = settings.poseGetter();
    target.theta = initial.angleTo(target);
    const double totalDistance = to_inches(initial.distance(target));
    if (totalDistance < 1e-3) {
        return;
    }

    const double direction = params.reversed ? -1.0 : 1.0;
    const double headingTarget = to_degrees(target.theta) + (params.reversed ? 180.0 : 0.0);
    const double speedScale = params.maxLateralSpeed.value() > 0.0 ? params.maxLateralSpeed.value() : 1.0;
    const double maxSpeed = profileMaxSpeedIps(settings, 0.0) * speedScale;
    const MotionProfile profile =
        makeMotionProfile(direction * totalDistance, maxSpeed, settings.profileMaxAccelIps2, 0.0, 0.0);

    resetWheelSpeedEstimates(*settings.leftMotors, *settings.rightMotors, to_inches(settings.wheelDiameter),
                             settings.driveGearRatio);
    const std::uint32_t startMs = pros::millis();
    std::uint32_t prevTick = startMs;

    while (!motionCancelled() && pros::Task::notify_take(true, 0) == 0) {
        if (pros::millis() - startMs > static_cast<std::uint32_t>(to_milliseconds(timeout))) {
            break;
        }

        const double timeSec = (pros::millis() - startMs) / 1000.0;
        double plannedPosition = 0.0;
        double plannedSpeed = 0.0;
        double plannedAccel = 0.0;
        motionProfileAt(profile, timeSec, plannedPosition, plannedSpeed, plannedAccel);

        const Pose pose = settings.poseGetter();
        const double remaining = to_inches(pose.distance(target));
        const double traveled = direction * (totalDistance - remaining);
        const double positionError = plannedPosition - traveled;

        if (timeSec >= profile.totalTimeSec &&
            (std::abs(positionError) < 0.5 || timeSec > profile.totalTimeSec + 0.75 || remaining < to_inches(params.earlyExitRange))) {
            break;
        }

        const double headingError = headingErrorDeg(headingTarget, to_degrees(pose.theta), TurnDirection::Auto);
        const double speedCommand = plannedSpeed + settings.profileLinearPositionGain * positionError;
        const double turnCommand = settings.profileHeadingHoldGain * headingError;

        driveWheelSpeedsDrivetrain(settings, speedCommand + turnCommand, speedCommand - turnCommand, plannedAccel,
                                   plannedAccel);
        pros::Task::delay_until(&prevTick, 10);
    }

    stopMotionDrivetrain(settings);
}

void moveToPoseProfiled(Pose target, Time timeout, MoveToPoseParams params, MotionSettings settings) {
    if (settings.poseGetter == nullptr || !requireProfiledDrive(settings, "moveToPoseProfiled")) {
        return;
    }

    const Pose initial = settings.poseGetter();
    const double distance = to_inches(initial.distance(target));
    const double headingError =
        std::abs(headingErrorDeg(to_degrees(target.theta), to_degrees(initial.theta), TurnDirection::Auto));
    if (distance < 0.5 && headingError < 2.0) {
        return;
    }
    if (distance < 0.5) {
        turnProfiled(target.theta, timeout, {}, settings, nullptr);
        return;
    }

    const double lead = std::max(params.lead, 0.0);
    const double headingRad = to_radians(target.theta) + (params.reversed ? M_PI : 0.0);
    const double leadIn = lead * distance;
    PathWaypoint start{to_inches(initial.x), to_inches(initial.y), 1.0};
    PathWaypoint carrot{to_inches(target.x) - std::sin(headingRad) * leadIn,
                        to_inches(target.y) - std::cos(headingRad) * leadIn, 1.0};
    PathWaypoint end{to_inches(target.x), to_inches(target.y), 1.0};
    const PlannedPath path = plannedPathFromWaypoints({start, carrot, end});
    if (path.samples.size() < 2) {
        return;
    }

    const double speedScale = params.maxLateralSpeed.value() > 0.0 ? params.maxLateralSpeed.value() : 1.0;
    const double maxSpeed = profileMaxSpeedIps(settings, 0.0) * speedScale;
    const PathPlan plan =
        planPath(path, maxSpeed, std::max(settings.profileMaxAccelIps2, 1.0), 120.0, 0.0, 0.0, true);
    followPlannedRamsete(path, plan, timeout, params.reversed, true, settings);
}

void turnProfiled(Angle target, Time timeout, TurnToParams params, MotionSettings settings, SwingSide* lockedSide) {
    if (settings.poseGetter == nullptr || !requireProfiledDrive(settings, "turnProfiled")) {
        return;
    }

    pros::MotorGroup* heldMotors = nullptr;
    pros::motor_brake_mode_e_t previousBrakeMode = pros::E_MOTOR_BRAKE_COAST;
    if (lockedSide != nullptr) {
        heldMotors = (*lockedSide == SwingSide::Left) ? settings.leftMotors : settings.rightMotors;
        previousBrakeMode = heldMotors->get_brake_mode();
        heldMotors->set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    }

    const Pose startPose = settings.poseGetter();
    const double startHeading = to_degrees(startPose.theta);
    const double deltaDeg = headingErrorDeg(to_degrees(target), startHeading, params.direction);
    const double maxRate = params.maxSpeed.value() > 0.0 ? params.maxSpeed.value() * settings.profileTurnSpeedDegPerSec
                                                       : settings.profileTurnSpeedDegPerSec;
    const MotionProfile profile = makeMotionProfile(deltaDeg, maxRate, settings.profileTurnAccelDegPerSec2, 0.0, 0.0);
    const double halfTrack = to_inches(settings.trackWidth) / 2.0;

    resetWheelSpeedEstimates(*settings.leftMotors, *settings.rightMotors, to_inches(settings.wheelDiameter),
                             settings.driveGearRatio);
    const std::uint32_t startMs = pros::millis();
    std::uint32_t prevTick = startMs;

    while (!motionCancelled() && pros::Task::notify_take(true, 0) == 0) {
        if (pros::millis() - startMs > static_cast<std::uint32_t>(to_milliseconds(timeout))) {
            break;
        }

        const double timeSec = (pros::millis() - startMs) / 1000.0;
        double plannedAngle = 0.0;
        double plannedRate = 0.0;
        double plannedAccel = 0.0;
        motionProfileAt(profile, timeSec, plannedAngle, plannedRate, plannedAccel);

        const double heading = to_degrees(settings.poseGetter().theta);
        const double shortestError = headingErrorDeg(to_degrees(target), heading, TurnDirection::Auto);
        if (timeSec >= profile.totalTimeSec &&
            (std::abs(shortestError) < 1.0 || timeSec > profile.totalTimeSec + 0.75)) {
            break;
        }

        const double rateCommand = plannedRate + settings.profileAngularPositionGain * (startHeading + plannedAngle - heading);
        const double wheelSpeed = rateCommand * M_PI / 180.0 * halfTrack;
        const double wheelAccel = plannedAccel * M_PI / 180.0 * halfTrack;

        if (lockedSide == nullptr) {
            driveWheelSpeedsDrivetrain(settings, wheelSpeed, -wheelSpeed, wheelAccel, -wheelAccel);
        } else if (*lockedSide == SwingSide::Left) {
            driveWheelSpeedsDrivetrain(settings, 0.0, -wheelSpeed, 0.0, -wheelAccel);
        } else {
            driveWheelSpeedsDrivetrain(settings, wheelSpeed, 0.0, wheelAccel, 0.0);
        }

        pros::Task::delay_until(&prevTick, 10);
    }

    if (heldMotors != nullptr) {
        heldMotors->set_brake_mode(previousBrakeMode);
    }
    stopMotionDrivetrain(settings);
}

} // namespace autumn