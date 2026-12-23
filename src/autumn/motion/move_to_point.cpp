#include "autumn/control/exit_condition.hpp"
#include "autumn/motion/motion_drive_sink.hpp"
#include "autumn/motion/motion_math.hpp"
#include "autumn/motion/motion_profiled.hpp"
#include "autumn/motion/move_to_point.hpp"

#include "pros/rtos.hpp"

#include <algorithm>
#include <cmath>
#include <optional>

namespace autumn {

namespace {

bool shouldExit(const MotionSettings&) { return motionCancelled() || pros::Task::notify_take(true, 0) != 0; }

} // namespace

void moveToPoint(Pose target, Time timeout, MoveToPointParams params, MotionSettings settings) {
    if (settings.drivetrain == nullptr || settings.poseGetter == nullptr) {
        return;
    }
    if (settings.driveFeedforward != nullptr && !profiledDriveReady(settings)) {
        requireProfiledDrive(settings, "moveToPoint");
        return;
    }
    if (profiledDriveReady(settings)) {
        moveToPointProfiled(target, timeout, params, settings);
        return;
    }

    PidController lateralFallback = makeLateralFallback(settings);
    PidController angularFallback = makeAngularFallback(settings);
    ScalarController& lateral = resolveLateral(settings, lateralFallback);
    ScalarController& angular = resolveAngular(settings, angularFallback);
    lateral.reset();
    angular.reset();

    const double maxLat = settings.maxVoltage * std::max(0.0, params.maxLateralSpeed.value());
    const double maxAng = settings.maxVoltage * std::max(0.0, params.maxAngularSpeed.value());
    const double minLat = settings.maxVoltage * std::abs(params.minLateralSpeed.value());
    const std::uint32_t start = pros::millis();
    std::uint32_t prevTick = start;
    double prevLateral = 0.0;
    double prevAngular = 0.0;
    bool close = false;
    std::optional<bool> prevSide;
    std::optional<bool> prevLineSettled;
    bool exitedForChain = false;
    double chainLeftMv = 0.0;
    double chainRightMv = 0.0;
    const double lineExitIn = to_inches(params.earlyExitRange);

    const Pose initial = settings.poseGetter();
    target.theta = initial.angleTo(target);

    const Length lateralSmallTol =
        settings.lateralSmallSettleError > 0_in ? settings.lateralSmallSettleError : settings.lateralSettleError;
    ExitCondition lateralSmall(to_inches(lateralSmallTol), settings.lateralSmallSettleTime);
    ExitCondition lateralLarge(to_inches(settings.lateralLargeSettleError), settings.lateralLargeSettleTime);
    StallTracker stall;
    stall.arm(start);
    Pose lastPose = initial;
    resetMotionProgress();
    sampleMotionProgress(initial);

    double chainedLeft = 0.0;
    double chainedRight = 0.0;
    if (takeChainedMinVoltage(chainedLeft, chainedRight)) {
        driveWheelMillivoltsDrivetrain(*settings.drivetrain, chainedLeft, chainedRight);
    }

    while (!shouldExit(settings)) {
        if (pros::millis() - start > static_cast<std::uint32_t>(to_milliseconds(timeout))) {
            break;
        }

        const Pose pose = settings.poseGetter();
        sampleMotionProgress(pose);
        if (stall.update(settings, pros::millis(), pose, lastPose)) {
            break;
        }
        const double distance = to_inches(pose.distance(target));
        if (distance <= to_inches(params.earlyExitRange) && to_inches(params.earlyExitRange) > 0.0) {
            break;
        }
        if (!close && distance < 7.5) {
            close = true;
        }

        const bool lineSettled = isLineSettled(pose, target, lineExitIn);
        if (params.chainMinVoltageMv > 0.0 && prevLineSettled.has_value() && lineSettled != *prevLineSettled) {
            exitedForChain = true;
            break;
        }
        prevLineSettled = lineSettled;

        const bool side = lineSettled;
        if (!prevSide.has_value()) {
            prevSide = side;
        }
        if (minLat > 0.0 && prevSide.has_value() && side != *prevSide) {
            break;
        }
        prevSide = side;

        const double bearingDeg = to_degrees(pose.angleTo(target));
        double faceDeg = bearingDeg;
        const double noseError = headingErrorDeg(bearingDeg, to_degrees(pose.theta), TurnDirection::Auto);
        // Target behind the nose: back up instead of turning around.
        if (!params.reversed && std::cos(noseError * M_PI / 180.0) < 0.0) {
            faceDeg = bearingDeg + 180.0;
        }
        const double robotDeg = to_degrees(pose.theta) + (params.reversed ? 180.0 : 0.0);
        const double angularError = headingErrorDeg(faceDeg, robotDeg, TurnDirection::Auto);
        double lateralError = distance * std::cos(noseError * M_PI / 180.0);
        lateralSmall.update(std::abs(lateralError), 10_ms);
        lateralLarge.update(std::abs(lateralError), 10_ms);

        double lateralOut = lateral.calculate(lateralError) * settings.commandScale;
        double angularOut = close ? 0.0 : angular.calculate(angularError) * settings.commandScale;
        angularOut = std::clamp(angularOut, -maxAng, maxAng);
        lateralOut = std::clamp(lateralOut, -maxLat, maxLat);
        if (!close) {
            lateralOut = std::clamp(lateralOut, prevLateral - settings.lateralSlew, prevLateral + settings.lateralSlew);
        }
        angularOut = std::clamp(angularOut, prevAngular - settings.angularSlew, prevAngular + settings.angularSlew);

        if (!close && minLat > 0.0) {
            const double sign = (params.reversed || lateralError < 0.0) ? -1.0 : 1.0;
            lateralOut = clampMinLateral(lateralOut, minLat, sign);
        }
        if (params.chainMinVoltageMv > 0.0) {
            const double sign = lateralOut >= 0.0 ? 1.0 : -1.0;
            lateralOut = clampMinLateral(lateralOut, params.chainMinVoltageMv, sign);
        }

        if (close && lateralLarge.getExit() && lateralSmall.getExit()) {
            break;
        }

        prevLateral = lateralOut;
        prevAngular = angularOut;
        driveScaledDrivetrain(*settings.drivetrain, lateralOut, angularOut, settings.maxVoltage);
        chainLeftMv = lateralOut + angularOut;
        chainRightMv = lateralOut - angularOut;
        pros::Task::delay_until(&prevTick, 10);
    }

    if (exitedForChain && params.chainMinVoltageMv > 0.0) {
        const double peak = std::max({std::abs(chainLeftMv), std::abs(chainRightMv), params.chainMinVoltageMv});
        const double scale = params.chainMinVoltageMv / peak;
        setChainedMinVoltage(chainLeftMv * scale, chainRightMv * scale);
        driveWheelMillivoltsDrivetrain(*settings.drivetrain, chainLeftMv * scale, chainRightMv * scale);
    } else if (minLat <= 0.0 && params.chainMinVoltageMv <= 0.0) {
        stopMotionDrivetrain(settings);
        clearChainedMinVoltage();
    }
}

} // namespace autumn
