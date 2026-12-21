#include "support.hpp"
#include "doctest.h"

#include "autumn/localization/ekf.hpp"
#include "autumn/localization/fusion.hpp"
#include "autumn/localization/mcl.hpp"
#include "autumn/localization/math.hpp"
#include "autumn/localization/relocalize.hpp"
#include "autumn/localization/odometry.hpp"
#include "autumn/motion/motion_handler.hpp"

#include "pros/distance.hpp"

#include <array>
#include <cmath>
#include <limits>

using namespace autumn;

TEST_CASE("EKF update ignores non-finite measurement") {
    autumn::localization::EKF ekf;
    ekf.reset({1.0f, 2.0f, 0.0f}, autumn::localization::Mat3::identity(1.0f));
    autumn::localization::LocPose nanMeas{std::numeric_limits<float>::quiet_NaN(), 0.0f, 0.0f};
    autumn::localization::Mat3 r = autumn::localization::Mat3::identity(0.5f);
    ekf.update(nanMeas, r);
    CHECK(ekf.state().x == doctest::Approx(1.0f));
}

TEST_CASE("EKF planar NIS matches XY block when heading unused") {
    autumn::localization::EKF ekf;
    ekf.reset({0.0f, 0.0f, 0.0f}, autumn::localization::Mat3::identity(1.0f));
    autumn::localization::LocPose meas{2.0f, 0.0f, 1.0f};
    autumn::localization::Mat3 r = autumn::localization::Mat3::identity(1.0f);
    r.m[2][2] = 100.0f;
    const float planar = ekf.innovationNISPlanar(meas, r);
    const float full = ekf.innovationNIS(meas, r);
    CHECK(planar < full);
    CHECK(planar == doctest::Approx(2.0f));
}

TEST_CASE("EKF Joseph update lowers innovation on consistent measurement") {
    autumn::localization::EKF ekf;
    autumn::localization::EKFConfig cfg{};
    ekf.setConfig(cfg);
    autumn::localization::LocPose start{10.0f, 5.0f, 0.0f};
    ekf.reset(start, autumn::localization::Mat3::identity(1.0f));

    OdomDelta delta{};
    delta.localY = 1.0f;
    delta.dt = 0.01f;
    ekf.predict(delta);

    autumn::localization::LocPose meas = ekf.state();
    meas.x += 0.5f;
    meas.y += 0.2f;
    autumn::localization::Mat3 r = autumn::localization::Mat3::identity(0.5f);
    const float nisBefore = ekf.innovationNIS(meas, r);
    ekf.update(meas, r);
    const float nisAfter = ekf.innovationNIS(meas, r);
    CHECK(nisBefore > 0.0f);
    CHECK(nisAfter < nisBefore);
}

TEST_CASE("MCL raycast agrees with wall at known pose") {
    pros::Distance left(1);
    left.setDistanceMm(static_cast<std::int32_t>(48.0 * 25.4));
    left.setConfidence(55);

    pros::Distance front(2);
    front.setDistanceMm(static_cast<std::int32_t>(24.0 * 25.4));
    front.setConfidence(55);

    autumn::localization::FieldConfig field{};
    autumn::localization::MCLConfig mclCfg{};
    mclCfg.numParticles = 120;
    mclCfg.minActiveSensors = 2;

    std::array<autumn::localization::SensorConfig, 4> sensors{};
    sensors[0] = {.sensor = &left, .dx = -5.0f, .dy = 0.0f, .dtheta = static_cast<float>(-M_PI / 2.0)};
    sensors[1] = {.sensor = &front, .dx = 0.0f, .dy = 4.0f, .dtheta = 0.0f};

    autumn::localization::MCL mcl;
    mcl.configure(field, mclCfg, sensors);
    mcl.reset({0.0f, 0.0f, 0.0f});

    const auto meas = mcl.update();
    CHECK(meas.valid);
    CHECK(meas.activeSensors >= 2);
    CHECK(meas.pose.distance({0.0f, 0.0f, 0.0f}) < 8.0f);
}

TEST_CASE("plannedBeamReset aligns X against west wall") {
    const auto corrected = autumn::localization::plannedBeamReset({}, Pose{-68.0, 0.0, 0.0}, inches(7.0), -1, true);
    REQUIRE(corrected.has_value());
    CHECK(to_inches(corrected->x) == doctest::Approx(-65.0).epsilon(0.01));
}

TEST_CASE("odometry records monotonic sequence deltas") {
    OdomConfig cfg{.trackWidth = 10_in, .wheelDiameter = 4_in};
    Odometry odom(cfg);
    odom.reset(Pose{});
    odom.update();
    odom.update();
    const auto deltas = odom.getOdomDeltasSince(0);
    CHECK(deltas.size() >= 2);
    CHECK(deltas.front().seq < deltas.back().seq);
}

TEST_CASE("motion_handler toggles fusion suppress for async motions") {
    pros::testing::resetClock();
    setMotionCancelled(false);

    OdomConfig odomCfg{.trackWidth = 10_in, .wheelDiameter = 4_in};
    Odometry odom(odomCfg);
    odom.reset(Pose{});

    autumn::localization::LocalizationConfig locCfg{};
    autumn::localization::Fusion fusion;
    fusion.configure(locCfg, odom);
    motion_handler::setFusion(&fusion);

    bool sawSuppressedWhileMoving = false;
    motion_handler::move([&] {
        for (int i = 0; i < 10; ++i) {
            if (fusion.isMotionCorrectionSuppressed()) {
                sawSuppressedWhileMoving = true;
            }
            pros::delay(5);
        }
    });
    while (motion_handler::isMoving()) {
        if (fusion.isMotionCorrectionSuppressed()) {
            sawSuppressedWhileMoving = true;
        }
        pros::delay(1);
    }

    CHECK(sawSuppressedWhileMoving);
    CHECK_FALSE(fusion.isMotionCorrectionSuppressed());

    motion_handler::setFusion(nullptr);
}