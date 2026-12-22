#include "doctest.h"

#include "support.hpp"

#include "autumn/localization/resolver.hpp"
#include "autumn/localization/odometry.hpp"
#include "autumn/localization/tracking_wheel.hpp"
#include "autumn/util/pose.hpp"
#include "autumn/util/units.hpp"

#include "pros/distance.hpp"
#include "pros/imu.hpp"
#include "pros/motor_group.hpp"
#include "pros/rotation.hpp"

#include <cmath>

using autumn::test::DiffDriveSim;
using autumn::test::PlantHook;
using namespace autumn;

TEST_CASE("full voltage drives forward in +y") {
    pros::MotorGroup left{1};
    pros::MotorGroup right{2};
    DiffDriveSim sim;
    sim.tauSec = 0.02;
    sim.bindDrive(&left, &right);
    PlantHook hook(sim);

    left.move_voltage(12000);
    right.move_voltage(12000);
    for (int i = 0; i < 100; ++i) {
        pros::delay(10);
    }

    const double freeIps = (600.0 / 60.0) * M_PI * 4.0;
    CHECK(sim.y() > freeIps * 0.85);
    CHECK(sim.x() == autumn::test::absApprox(0.0, 1.0));
    CHECK(sim.headingDegrees() == autumn::test::absApprox(0.0, 2.0));
}

TEST_CASE("left wheel forward and right wheel back turns clockwise") {
    pros::MotorGroup left{1};
    pros::MotorGroup right{2};
    DiffDriveSim sim;
    sim.tauSec = 0.02;
    sim.bindDrive(&left, &right);
    PlantHook hook(sim);

    left.move_voltage(12000);
    right.move_voltage(-12000);
    for (int i = 0; i < 40; ++i) {
        pros::delay(10);
    }

    CHECK(sim.headingDegrees() > 20.0);
    CHECK(sim.x() == autumn::test::absApprox(0.0, 2.0));
    CHECK(sim.y() == autumn::test::absApprox(0.0, 2.0));
}

TEST_CASE("offset tracking wheel measures the arc of a point turn") {
    pros::MotorGroup left{1};
    pros::MotorGroup right{2};
    pros::Rotation vertical(3);
    DiffDriveSim sim;
    sim.tauSec = 0.01;
    sim.bindDrive(&left, &right);
    sim.bindVertical(&vertical, 2.75, 2.0);
    PlantHook hook(sim);

    left.move_voltage(12000);
    right.move_voltage(-12000);
    for (int i = 0; i < 80; ++i) {
        pros::delay(10);
    }

    const double expected = -2.0 * sim.headingRadians();
    CHECK(sim.verticalInches() == autumn::test::absApprox(expected, 0.5));
}

TEST_CASE("sensor noise is optional and deterministic") {
    pros::MotorGroup left{1};
    pros::MotorGroup right{2};
    DiffDriveSim quiet;
    quiet.tauSec = 0.02;
    quiet.bindDrive(&left, &right);
    left.move_voltage(12000);
    right.move_voltage(12000);
    for (int i = 0; i < 30; ++i) {
        quiet.step(10);
    }

    DiffDriveSim again;
    again.tauSec = 0.02;
    again.bindDrive(&left, &right);
    for (int i = 0; i < 30; ++i) {
        again.step(10);
    }
    CHECK(again.y() == doctest::Approx(quiet.y()));

    DiffDriveSim noisy;
    noisy.tauSec = 0.02;
    noisy.noiseIn = 0.25;
    noisy.bindDrive(&left, &right);
    for (int i = 0; i < 30; ++i) {
        noisy.step(10);
    }
    // Noise is applied to the tracking-wheel travel, not the true pose.
    CHECK(noisy.verticalInches() != autumn::test::absApprox(quiet.verticalInches(), 0.05));
}

TEST_CASE("sim wall raycast drives PROS distance mm") {
    pros::Distance front(10);
    DiffDriveSim sim;
    sim.bindDistanceSensor({.sensor = &front, .dx = 0.0f, .dy = 4.0f, .dtheta = 0.0f});
    sim.setPose(0.0, 20.0, 0.0);
    CHECK(front.get_distance() ==
          doctest::Approx(static_cast<std::int32_t>(48.0 * 25.4)).epsilon(3));
}

TEST_CASE("diff-drive sim feeds wall distances through resolver") {
    pros::MotorGroup left(1);
    pros::MotorGroup right(2);
    pros::Imu imu(3);
    pros::Rotation vertical(4);
    pros::Distance frontDist(5);
    pros::Distance leftDist(6);

    DiffDriveSim sim;
    sim.tauSec = 0.03;
    sim.bindDrive(&left, &right);
    sim.bindImu(&imu);
    sim.bindVertical(&vertical, 2.75, 0.0);
    sim.bindDistanceSensor({.sensor = &frontDist, .dx = 0.0f, .dy = 4.0f, .dtheta = 0.0f});
    sim.bindDistanceSensor(
        {.sensor = &leftDist, .dx = -5.0f, .dy = 0.0f, .dtheta = static_cast<float>(-M_PI / 2.0)});
    sim.setPose(0.0, 0.0, 0.0);
    PlantHook hook(sim);

    TrackingWheel vWheel(&vertical, 2.75_in, 0_in);
    OdomConfig odomCfg;
    odomCfg.imu = &imu;
    odomCfg.verticalWheel = &vWheel;
    odomCfg.trackWidth = 10.5_in;
    odomCfg.wheelDiameter = 4_in;
    Odometry odom(odomCfg);
    odom.reset(simPose(sim));

    autumn::localization::LocalizationConfig locCfg{};
    locCfg.mcl.numParticles = 100;
    locCfg.mcl.minActiveSensors = 2;
    locCfg.resolver.mclPeriodMs = 25;
    locCfg.resolver.ekfPeriodMs = 10;
    locCfg.sensors[1] = autumn::localization::SensorConfig{
        .sensor = &frontDist, .dx = 0.0f, .dy = 4.0f, .dtheta = 0.0f, .minConfidence = 20};
    locCfg.sensors[0] = autumn::localization::SensorConfig{
        .sensor = &leftDist,
        .dx = -5.0f,
        .dy = 0.0f,
        .dtheta = static_cast<float>(-M_PI / 2.0),
        .minConfidence = 20};

    autumn::localization::Resolver resolver;
    resolver.configure(locCfg, odom);
    resolver.resetFilters(simPose(sim));

    resolver.start();
    odom.start();

    left.move_voltage(7000);
    right.move_voltage(7000);
    for (int i = 0; i < 35; ++i) {
        pros::delay(10);
    }
    left.move_voltage(0);
    right.move_voltage(0);
    pros::delay(30);

    const Pose estimated = odom.getPose();
    const auto debug = resolver.getDebug();

    resolver.stop();
    odom.stop();

    const double truthX = sim.x();
    const double truthY = sim.y();

    CHECK(truthY > 8.0);
    CHECK(truthY < 55.0);
    CHECK(debug.activeSensors >= 2);
    CHECK(debug.mclValid);
    const double odomErr =
        std::hypot(to_inches(estimated.x) - truthX, to_inches(estimated.y) - truthY);
    CHECK(odomErr < 12.0);
}
