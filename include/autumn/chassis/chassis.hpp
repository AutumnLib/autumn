#pragma once

#include "autumn/chassis/drive_curve.hpp"
#include "autumn/chassis/tank_drivetrain.hpp"
#include "autumn/control/controller.hpp"
#include "autumn/control/pid.hpp"
#include "autumn/motion/motion.hpp"
#include "autumn/motion/motion_fields.hpp"
#include "autumn/motion/follow.hpp"
#include "autumn/motion/motion_common.hpp"
#include "autumn/motion/motion_handler.hpp"
#include "autumn/motion/motion_profiled.hpp"
#include "autumn/motion/move_to_point.hpp"
#include "autumn/motion/move_to_pose.hpp"
#include "autumn/motion/turn_to.hpp"

#include "pros/motor_group.hpp"
#include "pros/rtos.hpp"

#include <algorithm>
#include <cstdint>
#include <memory>
#include <utility>

namespace autumn {

// Plain-struct chassis. AutumnContext is not required.
struct Drivetrain {
    pros::MotorGroup* left = nullptr;
    pros::MotorGroup* right = nullptr;
    double trackWidthIn = 10.5;
    double wheelDiameterIn = 4.0;
    double horizontalDrift = 2.0;
};

struct ControllerSettings {
    double kP = 0.0;
    double kI = 0.0;
    double kD = 0.0;
    double windupRange = 0.0;
    double smallError = 0.0;
    double smallErrorTimeoutMs = 0.0;
    double largeError = 0.0;
    double largeErrorTimeoutMs = 0.0;
    double slew = 0.0;
};

struct OdomSensors {
    TrackingWheel* vertical1 = nullptr;
    TrackingWheel* vertical2 = nullptr;
    TrackingWheel* horizontal1 = nullptr;
    TrackingWheel* horizontal2 = nullptr;
    pros::Imu* imu = nullptr;
};

using OdomSensorSet [[deprecated("use OdomSensors")]] = OdomSensors;

inline ControllerSettings fromPid(const PID& pid, double slew = 0.0) {
    return ControllerSettings{pid.kP(), pid.kI(), pid.kD(), pid.windupRange(), 0.0, 0.0, 0.0, 0.0, slew};
}

[[deprecated("use fromPid")]] inline ControllerSettings controllerSettingsFrom(const PID& pid, double slew = 0.0) {
    return fromPid(pid, slew);
}

inline MotionFields makeDefaultMotionFields(const Drivetrain& drivetrain, ControllerSettings lateral,
                                            ControllerSettings angular) {
    MotionFields fields;
    fields.drivetrain = std::make_unique<TankDrivetrain>(*drivetrain.left, *drivetrain.right, drivetrain.trackWidthIn,
                                                         drivetrain.wheelDiameterIn);
    fields.lateral =
        std::make_unique<PidController>(PID(lateral.kP, lateral.kI, lateral.kD, lateral.windupRange, true));
    fields.angular =
        std::make_unique<PidController>(PID(angular.kP, angular.kI, angular.kD, angular.windupRange, true));
    fields.resolver = nullptr;
    fields.settings.leftMotors = drivetrain.left;
    fields.settings.rightMotors = drivetrain.right;
    fields.settings.drivetrain = fields.drivetrain.get();
    fields.settings.trackWidth = inches(drivetrain.trackWidthIn);
    fields.settings.maxVoltage = 12000.0;
    return fields;
}

class Chassis {
public:
    /** Builds OdomConfig from LemLib-shaped sensor wiring (v1/v2, h1/h2). */
    static OdomConfig odomConfigFrom(const Drivetrain& drivetrain, const OdomSensors& sensors) {
        return OdomConfig{
            .trackWidth = inches(drivetrain.trackWidthIn),
            .wheelDiameter = inches(drivetrain.wheelDiameterIn),
            .verticalWheel = sensors.vertical1,
            .verticalWheel2 = sensors.vertical2,
            .horizontalWheel = sensors.horizontal1,
            .horizontalWheel2 = sensors.horizontal2,
            .imu = sensors.imu,
            .leftMotors = drivetrain.left,
            .rightMotors = drivetrain.right,
        };
    }

    // OdomSensors is stored and not applied. Pose comes from the Odometry argument.
    Chassis(Drivetrain drivetrain, ControllerSettings lateral, ControllerSettings angular,
                  OdomSensors sensors, Odometry& odometry, ExpoDriveCurve throttle = ExpoDriveCurve(),
                  ExpoDriveCurve steer = ExpoDriveCurve())
        : Chassis(makeDefaultMotionFields(drivetrain, lateral, angular), drivetrain, odometry, lateral, angular,
                  sensors, throttle, steer) {}

    explicit Chassis(MotionFields parts)
        : motion_(std::move(parts)),
          drivetrain_({.left = motion_.settings().leftMotors,
                       .right = motion_.settings().rightMotors,
                       .trackWidthIn = to_inches(motion_.settings().trackWidth),
                       .wheelDiameterIn = 4.0,
                       .horizontalDrift = 2.0}),
          throttle_{},
          steer_{},
          lateralSettings_{},
          angularSettings_{},
          sensors_{} {
        seedMotionSettings();
    }

    Pose getPose() const { return motion_.getPose(); }
    // LemLib call shape. Autumn Pose.theta is always stored as radians.
    // radians=false is the default team read (use to_degrees). radians=true is
    // the same pose; read theta with to_radians. Heading stays Autumn compass
    // (0 = +Y, clockwise). This does not apply LemLib 0.6's M_PI/2 frame shift.
    Pose getPose(bool radians) const {
        (void)radians;
        return getPose();
    }
    void setPose(const Pose& pose) {
        motion_.odometry().setPose(pose);
        if (localization::Resolver* resolver = motion_.resolver(); resolver != nullptr && resolver->isRunning()) {
            resolver->syncPose(pose);
        }
    }
    // Autumn Pose.theta is already radians internally. radians=false matches
    // Pose(x, y, headingDegrees). radians=true is the same stored pose.
    void setPose(const Pose& pose, bool radians) {
        (void)radians;
        setPose(pose);
    }
    void setPose(double xInches, double yInches, double headingDegrees = 0.0) {
        setPose(Pose(xInches, yInches, headingDegrees));
    }
    void setPose(double xInches, double yInches, double theta, bool radians) {
        if (radians) {
            setPose(Pose(inches(xInches), inches(yInches), Angle(theta)));
            return;
        }
        setPose(xInches, yInches, theta);
    }

    void calibrateImu() { motion_.odometry().calibrateImu(); }
    // LemLib: calibrate the IMU unless imu is false.
    void calibrate(bool imu = true) {
        if (imu) {
            calibrateImu();
        }
    }

    // Refresh Motion-owned settings from this facade (motors, PIDs, settle windows).
    void refreshMotionSettings() { seedMotionSettings(); }

    // Feedforward order is kV, kA, kS. RW-Template uses kS, kV, kA; copying RW
    // numbers in RW order swaps the gains.
    void setProfiledDrive(Feedforward feedforward, PID leftVelocityPid, PID rightVelocityPid) {
        driveFeedforward_ = feedforward;
        leftVelocityPid_ = leftVelocityPid;
        rightVelocityPid_ = rightVelocityPid;
        profiledDriveWired_ = true;
        if (auto* tank = dynamic_cast<TankDrivetrain*>(&motion_.drivetrain())) {
            tank->setVelocityGains(leftVelocityPid, rightVelocityPid, feedforward);
        }
        refreshMotionSettings();
    }

    void start() { motion_.start(); }
    void stop() { motion_.stop(); }

    void setBrakeMode(pros::motor_brake_mode_e_t mode) { motion_.drivetrain().setBrakeMode(mode); }

    void tank(int left, int right, bool disableDriveCurve = false) {
        const double leftStick =
            disableDriveCurve ? static_cast<double>(left) : throttle_.curve(static_cast<double>(left));
        const double rightStick =
            disableDriveCurve ? static_cast<double>(right) : throttle_.curve(static_cast<double>(right));
        applyWheelSticks(leftStick, rightStick);
    }

    void arcade(int throttle, int turn, bool disableDriveCurve = false, float desaturateBias = 0.5f) {
        double forward = disableDriveCurve ? static_cast<double>(throttle)
                                           : throttle_.curve(static_cast<double>(throttle));
        double steer = disableDriveCurve ? static_cast<double>(turn) : steer_.curve(static_cast<double>(turn));
        desaturateArcade(forward, steer, 127.0, static_cast<double>(desaturateBias));
        setArcadeSticks(forward, steer);
    }

    void curvature(int throttle, int turn, bool disableDriveCurve = false) {
        const double forward = disableDriveCurve ? static_cast<double>(throttle)
                                                 : throttle_.curve(static_cast<double>(throttle));
        const double steer = disableDriveCurve ? static_cast<double>(turn) : steer_.curve(static_cast<double>(turn));
        double leftOut = 0.0;
        double rightOut = 0.0;
        if (std::abs(forward) < 1e-3) {
            leftOut = steer;
            rightOut = -steer;
        } else {
            leftOut = forward + std::abs(forward) * steer / 127.0;
            rightOut = forward - std::abs(forward) * steer / 127.0;
        }
        applyWheelSticks(leftOut, rightOut);
    }

    IDrivetrain& drivetrainInterface() { return motion_.drivetrain(); }

    void waitUntilPoint(Pose target, Length radius) {
        motion_handler::waitUntilPoint(target, radius, [this] { return getPose(); });
    }

    void waitUntilPoint(double xInches, double yInches, double radiusInches) {
        waitUntilPoint(Pose(xInches, yInches), inches(radiusInches));
    }

    void waitUntilDistance(Length distance) {
        motion_handler::waitUntilDistance(distance, [this] { return getPose(); });
    }

    void waitUntilDistance(double distanceInches) { waitUntilDistance(inches(distanceInches)); }

    bool isInMotion() const { return motion_handler::isMoving(); }
    void cancelMotion() { motion_handler::cancel(); }
    void cancelAllMotions() { motion_handler::cancel(); }
    void waitUntilDone() {
        while (motion_handler::isMoving()) {
            pros::delay(5);
        }
    }

    void waitUntilTraveled(Length distance) { motion_handler::waitUntilTraveled(distance); }

    void waitUntilTraveled(double distanceInches) { waitUntilTraveled(inches(distanceInches)); }

    void waitUntilTurned(Angle amount) { motion_handler::waitUntilTurned(amount); }

    void waitUntilTurned(double degreesAmount) { waitUntilTurned(degrees(degreesAmount)); }

    PID& lateralPid() { return static_cast<PidController&>(motion_.lateral()).pid(); }
    PID& angularPid() { return static_cast<PidController&>(motion_.angular()).pid(); }

    void moveToPoint(Pose target, Time timeout, MoveToPointParams params = {}, bool async = true) {
        auto run = [=, this] { autumn::moveToPoint(target, timeout, params, settings()); };
        runOrDispatch(run, async);
    }

    void moveToPoint(double xInches, double yInches, std::uint32_t timeoutMs, MoveToPointParams params = {},
                     bool async = true) {
        moveToPoint(Pose(xInches, yInches), milliseconds(timeoutMs), params, async);
    }

    void moveToPose(Pose target, Time timeout, MoveToPoseParams params = {}, bool async = true) {
        // LemLib: a zero drift in the params means "use the drivetrain value", so
        // only fill it in when the caller left it unset.
        if (params.horizontalDrift == 0.0) {
            params.horizontalDrift = drivetrain_.horizontalDrift;
        }
        auto run = [=, this] { autumn::moveToPose(target, timeout, params, settings()); };
        runOrDispatch(run, async);
    }

    // Profiled pose motion. Requires setProfiledDrive. Does not replace moveToPose.
    void moveToPoseProfiled(Pose target, Time timeout, MoveToPoseParams params = {}, bool async = true) {
        auto run = [=, this] { autumn::moveToPoseProfiled(target, timeout, params, settings()); };
        runOrDispatch(run, async);
    }

    void moveToPoseProfiled(double xInches, double yInches, double headingDegrees, std::uint32_t timeoutMs,
                            MoveToPoseParams params = {}, bool async = true) {
        moveToPoseProfiled(Pose(xInches, yInches, headingDegrees), milliseconds(timeoutMs), params, async);
    }

    void turnToHeading(Angle target, Time timeout, TurnToParams params = {}, bool async = true) {
        auto run = [=, this] { autumn::turnToHeading(target, timeout, params, settings()); };
        runOrDispatch(run, async);
    }

    void turnToHeading(double headingDegrees, std::uint32_t timeoutMs, TurnToParams params = {}, bool async = true) {
        turnToHeading(degrees(headingDegrees), milliseconds(timeoutMs), params, async);
    }

    void turnToPoint(Pose target, Time timeout, TurnToParams params = {}, bool async = true) {
        auto run = [=, this] { autumn::turnToPoint(target, timeout, params, settings()); };
        runOrDispatch(run, async);
    }

    void swingToHeading(Angle target, SwingSide side, Time timeout, TurnToParams params = {}, bool async = true) {
        auto run = [=, this] { autumn::swingToHeading(target, side, timeout, params, settings()); };
        runOrDispatch(run, async);
    }

    void swingToPoint(Pose target, SwingSide side, Time timeout, TurnToParams params = {}, bool async = true) {
        auto run = [=, this] { autumn::swingToPoint(target, side, timeout, params, settings()); };
        runOrDispatch(run, async);
    }

    void follow(const asset& path, Length lookahead, Time timeout, bool reversed = false, FollowParams params = {},
                bool async = true) {
        auto run = [=, this] { autumn::follow(path, lookahead, timeout, reversed, params, settings()); };
        runOrDispatch(run, async);
    }

    void follow(const asset& path, double lookaheadInches, std::uint32_t timeoutMs, bool reversed = false,
                FollowParams params = {}, bool async = true) {
        follow(path, inches(lookaheadInches), milliseconds(timeoutMs), reversed, params, async);
    }

    // Planned path choices. Geometry and tracker are independent. Default follow() stays LemLib pursuit.
    void followPath(const asset& path, Time timeout, bool reversed = false, PathFollowParams params = {},
                    bool async = true) {
        auto run = [=, this] { autumn::followPath(path, timeout, reversed, params, settings()); };
        runOrDispatch(run, async);
    }

    void followPath(const asset& path, std::uint32_t timeoutMs, bool reversed = false, PathFollowParams params = {},
                    bool async = true) {
        followPath(path, milliseconds(timeoutMs), reversed, params, async);
    }

    // The MotionSettings this facade hands to each motion. Public so a caller can
    // inspect or extend the wiring without duplicating it.
    MotionSettings settings() {
        MotionSettings out;
        out.poseGetter = [this] { return getPose(); };
        out.drivetrain = &motion_.drivetrain();
        out.leftMotors = drivetrain_.left;
        out.rightMotors = drivetrain_.right;
        out.trackWidth = inches(drivetrain_.trackWidthIn);
        out.wheelDiameter = inches(drivetrain_.wheelDiameterIn);
        out.driveGearRatio = 1.0;
        out.lateralPid = &lateralPid();
        out.angularPid = &angularPid();
        out.lateralController = dynamic_cast<ScalarController*>(&motion_.lateral());
        out.angularController = dynamic_cast<ScalarController*>(&motion_.angular());
        out.maxVoltage = 12000.0;
        out.lateralSlew = slewFor(lateralSettings_);
        out.angularSlew = slewFor(angularSettings_);
        if (lateralSettings_.smallError > 0.0) {
            out.lateralSettleError = inches(lateralSettings_.smallError);
            out.lateralSmallSettleError = inches(lateralSettings_.smallError);
            out.lateralSmallSettleTime = milliseconds(lateralSettings_.smallErrorTimeoutMs);
        }
        if (lateralSettings_.largeError > 0.0) {
            out.lateralLargeSettleError = inches(lateralSettings_.largeError);
            out.lateralLargeSettleTime = milliseconds(lateralSettings_.largeErrorTimeoutMs);
        }
        if (angularSettings_.smallError > 0.0) {
            out.angularSettleError = degrees(angularSettings_.smallError);
            out.angularSmallSettleError = degrees(angularSettings_.smallError);
            out.angularSmallSettleTime = milliseconds(angularSettings_.smallErrorTimeoutMs);
        }
        if (angularSettings_.largeError > 0.0) {
            out.angularLargeSettleError = degrees(angularSettings_.largeError);
            out.angularLargeSettleTime = milliseconds(angularSettings_.largeErrorTimeoutMs);
        }
        if (profiledDriveWired_) {
            out.driveFeedforward = &driveFeedforward_;
            out.leftVelocityPid = &leftVelocityPid_;
            out.rightVelocityPid = &rightVelocityPid_;
            const auto* tank = dynamic_cast<const TankDrivetrain*>(&motion_.drivetrain());
            out.profiledVelocityDriveReady = tank != nullptr && tank->velocityLoopConfigured();
        }
        return out;
    }

private:
    Chassis(MotionFields fields, Drivetrain drivetrain, Odometry& odometry, ControllerSettings lateral,
            ControllerSettings angular, OdomSensors sensors, ExpoDriveCurve throttle, ExpoDriveCurve steer)
        : motion_(std::move(fields), &odometry),
          drivetrain_(drivetrain),
          throttle_(throttle),
          steer_(steer),
          lateralSettings_(lateral),
          angularSettings_(angular),
          sensors_(sensors) {
        seedMotionSettings();
    }

    void seedMotionSettings() { motion_.replaceSettings(settings()); }

    static void desaturateArcade(double& throttle, double& turn, double limit, double bias) {
        const double left = throttle + turn;
        const double right = throttle - turn;
        const double maxPower = std::max(std::abs(left), std::abs(right));
        if (maxPower <= limit) {
            return;
        }
        const double leftPriority = std::abs(throttle + turn * bias) / maxPower;
        const double rightPriority = std::abs(throttle - turn * bias) / maxPower;
        const double scale = std::min(leftPriority, rightPriority) * limit / maxPower;
        throttle *= scale;
        turn *= scale;
    }

    void setArcadeSticks(double forward, double turn) {
        constexpr double stickToMv = 12000.0 / 127.0;
        motion_.drivetrain().setVoltage(
            ChassisVoltageCommand{forward * stickToMv, 0.0, turn * stickToMv});
    }

    void applyWheelSticks(double leftStick, double rightStick) {
        constexpr double stickToMv = 12000.0 / 127.0;
        const double leftMv = leftStick * stickToMv;
        const double rightMv = rightStick * stickToMv;
        motion_.drivetrain().setVoltage(ChassisVoltageCommand{
            (leftMv + rightMv) / 2.0,
            0.0,
            (leftMv - rightMv) / 2.0,
        });
    }

    // LemLib expresses slew on the 0-127 command scale; motions run in millivolts.
    // A zero slew in LemLib means "unlimited", which is what 1e9 enforces here.
    static double slewFor(const ControllerSettings& controller) {
        if (controller.slew <= 0.0) {
            return 1.0e9;
        }
        return controller.slew / 127.0 * 12000.0;
    }

    void runOrDispatch(std::function<void()> run, bool async) {
        if (async) {
            motion_handler::move(std::move(run));
            return;
        }
        // A blocking motion owns the caller's task, so it must clear any cancel
        // left over from a previous motion and must not depend on the handler's
        // task state. motionCancelled() is still honored inside the motion loop.
        setMotionCancelled(false);
        run();
    }

    Motion motion_;
    Drivetrain drivetrain_;
    ExpoDriveCurve throttle_;
    ExpoDriveCurve steer_;
    ControllerSettings lateralSettings_;
    ControllerSettings angularSettings_;
    OdomSensors sensors_;
    Feedforward driveFeedforward_{};
    PID leftVelocityPid_{0.03, 0.0, 0.0, 0.0, false};
    PID rightVelocityPid_{0.03, 0.0, 0.0, 0.0, false};
    bool profiledDriveWired_ = false;
};

} // namespace autumn
