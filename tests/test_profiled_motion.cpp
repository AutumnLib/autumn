#include "support.hpp"
#include "doctest.h"

#include "autumn/chassis/chassis.hpp"
#include "autumn/control/velocity_drive.hpp"
#include "autumn/localization/odometry.hpp"
#include "autumn/motion/move_to_point.hpp"
#include "autumn/motion/path.hpp"

#include "pros/motor_group.hpp"

#include <cmath>

using namespace autumn;

TEST_CASE("makeMotionProfile matches RW 48 in trapezoid timing") {
    const MotionProfile profile = makeMotionProfile(48.0, 60.0, 120.0);
    CHECK(profile.peakSpeedIps == doctest::Approx(60.0));
    CHECK(profile.accelTimeSec == doctest::Approx(0.5));
    CHECK(profile.totalTimeSec == doctest::Approx(1.3));
}

TEST_CASE("wheelSpeedIpsFromMotorRpm interprets get_actual_velocity as motor RPM") {
    pros::MotorGroup motor{1};
    constexpr double kDiameterIn = 4.0;
    constexpr double kGearRatio = 1.0;
    constexpr double kMotorRpm = 120.0;
    motor.setActualVelocityRpm(kMotorRpm);
    const double expected = (kMotorRpm / 60.0) * kGearRatio * M_PI * kDiameterIn;
    CHECK(wheelSpeedIpsFromMotorRpm(kMotorRpm, kDiameterIn, kGearRatio) == doctest::Approx(expected));
    CHECK(readWheelSpeedIps(motor, kDiameterIn, kGearRatio) == doctest::Approx(expected));
}

TEST_CASE("driveWheelSpeeds applies feedforward and velocity PID in millivolts") {
    pros::MotorGroup left{1};
    pros::MotorGroup right{2};
    left.setActualVelocityRpm(0.0);
    right.setActualVelocityRpm(0.0);
    Feedforward ff(100.0, 50.0, 500.0);
    PID leftVel(10.0, 0.0, 0.0, 0.0, false);
    PID rightVel(10.0, 0.0, 0.0, 0.0, false);
    MotionSettings settings;
    settings.leftMotors = &left;
    settings.rightMotors = &right;
    settings.driveFeedforward = &ff;
    settings.leftVelocityPid = &leftVel;
    settings.rightVelocityPid = &rightVel;
    settings.maxVoltage = 12000.0;
    settings.wheelDiameter = 4_in;
    settings.driveGearRatio = 1.0;
    settings.profiledVelocityDriveReady = true;
    resetWheelSpeedEstimates(left, right, 4.0, 1.0);
    driveWheelSpeeds(left, right, 4.0, 4.0, 0.0, 0.0, settings);
    CHECK(left.commandedVoltage() > 0);
    CHECK(right.commandedVoltage() > 0);
    CHECK(left.commandedVoltage() == right.commandedVoltage());
}

TEST_CASE("moveToPoint uses profiled wheel control when feedforward is wired") {
    pros::testing::resetClock();
    pros::testing::setDelayHook(nullptr);
    setMotionCancelled(false);

    pros::MotorGroup left{1};
    pros::MotorGroup right{2};
    OdomConfig odomConfig;
    odomConfig.trackWidth = 10.5_in;
    odomConfig.leftMotors = &left;
    odomConfig.rightMotors = &right;
    Odometry odometry(odomConfig);
    Chassis chassis(Drivetrain{&left, &right, 10.5, 4.0, 2.0}, ControllerSettings{}, ControllerSettings{},
                    OdomSensorSet{}, odometry);
    chassis.setProfiledDrive(Feedforward(200.0, 20.0, 800.0), PID(5.0, 0.0, 0.0, 0.0, false),
                             PID(5.0, 0.0, 0.0, 0.0, false));
    chassis.setPose(Pose(0.0, 0.0, 0.0));

    MotionSettings settings = chassis.settings();
    settings.poseGetter = [&] { return chassis.getPose(); };
    settings.profileMaxSpeedIps = 30.0;

    bool commanded = false;
    pros::testing::setDelayHook([&](std::uint32_t) {
        if (left.commandedVoltage() != 0 || right.commandedVoltage() != 0) {
            commanded = true;
        }
        chassis.setPose(Pose(0.0, 1.0, 0.0));
    });

    moveToPoint(Pose(0.0, 24.0, 0.0), 200_ms, {}, settings);
    pros::testing::setDelayHook(nullptr);
    CHECK(commanded);
}