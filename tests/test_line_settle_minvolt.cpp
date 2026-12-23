#include "support.hpp"
#include "doctest.h"

#include "autumn/chassis/tank_drivetrain.hpp"
#include "autumn/motion/motion_common.hpp"
#include "autumn/motion/motion_math.hpp"
#include "autumn/motion/move_to_point.hpp"

#include "pros/motor_group.hpp"

using namespace autumn;

TEST_CASE("isLineSettled matches mikLib half-plane") {
    CHECK_FALSE(isLineSettled(0.0, 0.0, 0.0, 10.0, 0_deg, 0.0));
    CHECK(isLineSettled(0.0, 12.0, 0.0, 10.0, 0_deg, 0.0));
    CHECK(isLineSettled(0.0, 10.5, 0.0, 10.0, 0_deg, 0.5));
}

TEST_CASE("chained min voltage hands off between motions") {
    pros::testing::resetClock();
    pros::testing::setDelayHook(nullptr);
    setMotionCancelled(false);
    clearChainedMinVoltage();

    pros::MotorGroup left{1};
    pros::MotorGroup right{2};
    TankDrivetrain tank{left, right, 10.5, 4.0};
    MotionSettings settings;
    settings.leftMotors = &left;
    settings.rightMotors = &right;
    settings.drivetrain = &tank;
    settings.maxVoltage = 12000.0;
    double yIn = 0.0;
    settings.poseGetter = [&] { return Pose(0.0, yIn, 0.0); };

    MoveToPointParams params;
    params.chainMinVoltageMv = 3000.0;
    params.earlyExitRange = 0_in;

    int ticks = 0;
    pros::testing::setDelayHook([&](std::uint32_t) {
        ++ticks;
        if (ticks >= 2) {
            yIn = 11.0;
        }
    });

    moveToPoint(Pose(0.0, 10.0, 0.0), 2000_ms, params, settings);
    pros::testing::setDelayHook(nullptr);

    double chainedLeft = 0.0;
    double chainedRight = 0.0;
    CHECK(takeChainedMinVoltage(chainedLeft, chainedRight));
    CHECK(std::abs(chainedLeft) >= 2500.0);
    CHECK(std::abs(chainedRight) >= 2500.0);
}