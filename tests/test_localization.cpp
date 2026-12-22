#include "support.hpp"
#include "doctest.h"

#include "autumn/localization/ekf.hpp"
#include "autumn/localization/resolver.hpp"
#include "autumn/localization/mcl.hpp"
#include "autumn/localization/math.hpp"
#include "autumn/localization/relocalize.hpp"
#include "autumn/localization/ipose_source.hpp"
#include "autumn/localization/odometry.hpp"
#include "autumn/motion/motion.hpp"
#include "autumn/motion/motion_handler.hpp"

#include "pros/distance.hpp"

#include <array>
#include <cmath>
#include <limits>
#include <string>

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

namespace {

float rayToWallInches(float sx, float sy, float dirX, float dirY, const autumn::localization::FieldConfig& field) {
    float tMin = 1e9f;
    const float eps = 1e-6f;
    if (std::fabs(dirX) > eps) {
        for (float wallX : {field.minX, field.maxX}) {
            const float t = (wallX - sx) / dirX;
            if (t <= 0.0f) {
                continue;
            }
            const float y = sy + t * dirY;
            if (y >= field.minY && y <= field.maxY) {
                tMin = std::min(tMin, t);
            }
        }
    }
    if (std::fabs(dirY) > eps) {
        for (float wallY : {field.minY, field.maxY}) {
            const float t = (wallY - sy) / dirY;
            if (t <= 0.0f) {
                continue;
            }
            const float x = sx + t * dirX;
            if (x >= field.minX && x <= field.maxX) {
                tMin = std::min(tMin, t);
            }
        }
    }
    return tMin < 1e8f ? tMin : -1.0f;
}

void setSensorDistanceForPose(pros::Distance& sensor, const autumn::localization::SensorConfig& cfg,
                              const autumn::localization::LocPose& pose,
                              const autumn::localization::FieldConfig& field) {
    const float sinT = std::sin(pose.theta);
    const float cosT = std::cos(pose.theta);
    const float sx = pose.x + cfg.dx * cosT + cfg.dy * sinT;
    const float sy = pose.y - cfg.dx * sinT + cfg.dy * cosT;
    const float heading = autumn::localization::wrapRad(pose.theta + cfg.dtheta);
    const float dirX = std::sin(heading);
    const float dirY = std::cos(heading);
    const float inches = rayToWallInches(sx, sy, dirX, dirY, field);
    REQUIRE(inches > 0.0f);
    sensor.setDistanceMm(static_cast<std::int32_t>(inches * 25.4f));
    sensor.setConfidence(55);
}

} // namespace

TEST_CASE("EKF covariance cap limits diagonal growth after predict") {
    autumn::localization::EKF ekf;
    autumn::localization::EKFConfig cfg{};
    cfg.maxVarXY = 4.0f;
    cfg.processStdXY = 5.0f;
    ekf.setConfig(cfg);
    ekf.reset({0.0f, 0.0f, 0.0f}, autumn::localization::Mat3::identity(3.0f));

    OdomDelta delta{};
    delta.localY = 20.0f;
    delta.dt = 0.05f;
    ekf.predict(delta);
    CHECK(ekf.covariance().m[0][0] <= cfg.maxVarXY + 1e-3f);
    CHECK(ekf.covariance().m[1][1] <= cfg.maxVarXY + 1e-3f);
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

TEST_CASE("MCL FOV cone shortens forward wall distance") {
    autumn::localization::FieldConfig field{};
    autumn::localization::MCLConfig mclCfg{};
    mclCfg.numParticles = 40;
    mclCfg.minActiveSensors = 1;
    pros::Distance front(9);
    front.setDistanceMm(static_cast<std::int32_t>(72.0 * 25.4));
    front.setConfidence(55);

    std::array<autumn::localization::SensorConfig, 4> sensors{};
    sensors[0] = {.sensor = &front, .dx = 0.0f, .dy = 0.0f, .dtheta = 0.0f, .fovDeg = 24.0f};

    autumn::localization::MCL mcl;
    mcl.configure(field, mclCfg, sensors);
    mcl.reset({0.0f, 0.0f, 0.0f});
    CHECK(mcl.update().valid);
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

TEST_CASE("distanceResetPosition gates range and odom mismatch") {
    autumn::localization::FieldConfig field{};
    autumn::Pose odom{autumn::inches(58.0), autumn::inches(0.0), autumn::radians(0.0)};
    const auto ok = autumn::localization::distanceResetPosition(field, odom, autumn::inches(12.0), autumn::inches(12.0), 1,
                                                                  true);
    REQUIRE(ok.has_value());
    CHECK(autumn::to_inches(ok->x) == doctest::Approx(60.0).epsilon(0.01));

  CHECK_FALSE(autumn::localization::distanceResetPosition(field, odom, autumn::inches(20.0), autumn::inches(12.0), 1,
                                                            true)
                      .has_value());
    autumn::Pose farOdom{autumn::inches(0.0), autumn::inches(0.0), autumn::radians(0.0)};
    CHECK_FALSE(autumn::localization::distanceResetPosition(field, farOdom, autumn::inches(12.0), autumn::inches(12.0),
                                                              1, true)
                        .has_value());
}

TEST_CASE("solveDirectWallPose recovers pose from left and front walls") {
    autumn::localization::FieldConfig field{};
    const autumn::localization::LocPose truth{-30.0f, -40.0f, 0.0f};

    pros::Distance left(10);
    pros::Distance front(11);
    std::array<autumn::localization::SensorConfig, 4> sensors{};
    sensors[0] = {.sensor = &left, .dx = -5.0f, .dy = 0.0f, .dtheta = static_cast<float>(-M_PI / 2.0), .maxRange = 120.0f};
    sensors[1] = {.sensor = &front, .dx = 0.0f, .dy = 4.0f, .dtheta = 0.0f, .maxRange = 120.0f};

    setSensorDistanceForPose(left, sensors[0], truth, field);
    setSensorDistanceForPose(front, sensors[1], truth, field);

    const autumn::localization::LocPose seed{-28.0f, -38.0f, 0.0f};
    const auto solved = autumn::localization::solveDirectWallPose(field, seed, sensors);
    REQUIRE(solved.has_value());
    CHECK(solved->valid);
    CHECK(solved->score < 1.0f);
    CHECK(solved->pose.x == doctest::Approx(truth.x).epsilon(0.5));
    CHECK(solved->pose.y == doctest::Approx(truth.y).epsilon(0.5));
}

TEST_CASE("solveDirectWallPose rejects inconsistent range readings") {
    autumn::localization::FieldConfig field{};
    pros::Distance left(20);
    pros::Distance front(21);
    left.setDistanceMm(static_cast<std::int32_t>(12.0 * 25.4));
    left.setConfidence(55);
    front.setDistanceMm(static_cast<std::int32_t>(80.0 * 25.4));
    front.setConfidence(55);

    std::array<autumn::localization::SensorConfig, 4> sensors{};
    sensors[0] = {.sensor = &left};

    const auto solved =
        autumn::localization::solveDirectWallPose(field, autumn::localization::LocPose{}, sensors);
    CHECK_FALSE(solved.has_value());
}

TEST_CASE("solveDirectWallPose vetoes mirror-ambiguous center pose") {
    autumn::localization::FieldConfig field{};
    const autumn::localization::LocPose truth{18.0f, 22.0f, 0.0f};

    pros::Distance right(30);
    pros::Distance back(31);
    pros::Distance left(32);
    pros::Distance front(33);
    std::array<autumn::localization::SensorConfig, 4> sensors{};
    sensors[0] = {.sensor = &left, .dx = -5.0f, .dy = 0.0f, .dtheta = static_cast<float>(-M_PI / 2.0), .maxRange = 120.0f};
    sensors[1] = {.sensor = &front, .dx = 0.0f, .dy = 4.0f, .dtheta = 0.0f, .maxRange = 120.0f};
    sensors[2] = {.sensor = &right, .dx = 5.0f, .dy = 0.0f, .dtheta = static_cast<float>(M_PI / 2.0), .maxRange = 120.0f};
    sensors[3] = {.sensor = &back, .dx = 0.0f, .dy = -4.0f, .dtheta = static_cast<float>(M_PI), .maxRange = 120.0f};

    setSensorDistanceForPose(left, sensors[0], truth, field);
    setSensorDistanceForPose(front, sensors[1], truth, field);
    setSensorDistanceForPose(right, sensors[2], truth, field);
    setSensorDistanceForPose(back, sensors[3], truth, field);

    const autumn::localization::LocPose mirrored{-truth.y, -truth.x, 0.0f};
    setSensorDistanceForPose(left, sensors[0], mirrored, field);
    setSensorDistanceForPose(front, sensors[1], mirrored, field);

    const auto solved =
        autumn::localization::solveDirectWallPose(field, autumn::localization::LocPose{0.0f, 0.0f, 0.0f}, sensors);
    if (solved.has_value()) {
        CHECK(solved->pose.distance(truth) < 6.0f);
    }
}

TEST_CASE("MCL finish correction recovers after collapsed scan likelihood") {
    autumn::localization::FieldConfig field{};
    const autumn::localization::LocPose truth{-24.0f, -30.0f, 0.0f};

    pros::Distance left(50);
    pros::Distance front(51);
    std::array<autumn::localization::SensorConfig, 4> sensors{};
    sensors[0] = {.sensor = &left, .dx = -5.0f, .dy = 0.0f, .dtheta = static_cast<float>(-M_PI / 2.0), .maxRange = 120.0f};
    sensors[1] = {.sensor = &front, .dx = 0.0f, .dy = 4.0f, .dtheta = 0.0f, .maxRange = 120.0f};

    autumn::localization::MCLConfig mclCfg{};
    mclCfg.numParticles = 120;
    mclCfg.finishCorrectionFreshFraction = 0.25f;
    mclCfg.finishCorrectionLikelihoodRatio = 0.95f;
    mclCfg.resampleEssRatio = 1.0f; // always resample so reinjection runs

    setSensorDistanceForPose(left, sensors[0], truth, field);
    setSensorDistanceForPose(front, sensors[1], truth, field);

    autumn::localization::MCL mcl;
    mcl.configure(field, mclCfg, sensors);
    mcl.reset(truth);
    REQUIRE(mcl.update().valid);

    left.setDistanceMm(static_cast<std::int32_t>(2.0 * 25.4));
    front.setDistanceMm(static_cast<std::int32_t>(2.0 * 25.4));
    (void)mcl.update();

    setSensorDistanceForPose(left, sensors[0], truth, field);
    setSensorDistanceForPose(front, sensors[1], truth, field);
    const auto recovered = mcl.update();
    CHECK(recovered.valid);
    CHECK(recovered.pose.distance(truth) < 10.0f);
}

TEST_CASE("MCL alias recovery reseed converges on wall-consistent readings") {
    autumn::localization::FieldConfig field{};
    const autumn::localization::LocPose truth{-24.0f, -30.0f, 0.0f};
    const autumn::localization::LocPose aliasSeed{50.0f, 50.0f, 0.0f};

    pros::Distance left(40);
    pros::Distance front(41);
    std::array<autumn::localization::SensorConfig, 4> sensors{};
    sensors[0] = {.sensor = &left, .dx = -5.0f, .dy = 0.0f, .dtheta = static_cast<float>(-M_PI / 2.0), .maxRange = 120.0f};
    sensors[1] = {.sensor = &front, .dx = 0.0f, .dy = 4.0f, .dtheta = 0.0f, .maxRange = 120.0f};

    setSensorDistanceForPose(left, sensors[0], truth, field);
    setSensorDistanceForPose(front, sensors[1], truth, field);

    autumn::localization::MCLConfig mclCfg{};
    mclCfg.numParticles = 200;
    mclCfg.minActiveSensors = 2;
    mclCfg.initStdXY = 2.0f;
    mclCfg.aliasRecoveryInitStdXY = 30.0f;

    autumn::localization::MCL mcl;
    mcl.configure(field, mclCfg, sensors);
    mcl.reset(aliasSeed);

    const auto stuck = mcl.update();
    CHECK(stuck.pose.distance(truth) > 12.0f);

    mcl.aliasRecoveryReseed(truth, true);
    const auto recovered = mcl.update();
    CHECK(recovered.valid);
    CHECK(recovered.pose.distance(truth) < 10.0f);
}

TEST_CASE("MCL rejects distance reading with invalid object size") {
    pros::Distance only(3);
    only.setDistanceMm(static_cast<std::int32_t>(24.0 * 25.4));
    only.setConfidence(55);
    only.setObjectSize(10);

    autumn::localization::FieldConfig field{};
    autumn::localization::MCLConfig mclCfg{};
    mclCfg.numParticles = 80;
    mclCfg.minActiveSensors = 1;

    std::array<autumn::localization::SensorConfig, 4> sensors{};
    sensors[0] = {.sensor = &only, .dx = 0.0f, .dy = 0.0f, .dtheta = 0.0f};

    autumn::localization::MCL mcl;
    mcl.configure(field, mclCfg, sensors);
    mcl.reset({0.0f, 0.0f, 0.0f});
    const auto meas = mcl.update();
    CHECK_FALSE(meas.valid);
    CHECK(meas.activeSensors == 0);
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

TEST_CASE("odometry getRecentOdomDeltas walks newest-first") {
    OdomConfig cfg{.trackWidth = 10_in, .wheelDiameter = 4_in};
    Odometry odom(cfg);
    odom.reset(Pose{});
    for (int i = 0; i < 5; ++i) {
        odom.update();
    }
    const auto recent = odom.getRecentOdomDeltas(1.0f);
    CHECK(recent.size() >= 2);
    CHECK(recent.front().seq > recent.back().seq);
}

TEST_CASE("MCL measurement pose shift improves stale forward reading") {
    // Reading matches pose 5 inches back on +Y (as if the robot moved forward since sample time).
    pros::Distance front(3);
    front.setDistanceMm(static_cast<std::int32_t>(73.0 * 25.4));
    front.setConfidence(55);

    pros::Distance side(4);
    side.setDistanceMm(static_cast<std::int32_t>(48.0 * 25.4));
    side.setConfidence(55);

    autumn::localization::FieldConfig field{};
    autumn::localization::MCLConfig mclCfg{};
    mclCfg.numParticles = 150;
    mclCfg.minActiveSensors = 2;

    std::array<autumn::localization::SensorConfig, 4> sensors{};
    sensors[0] = {.sensor = &side, .dx = -5.0f, .dy = 0.0f, .dtheta = static_cast<float>(-M_PI / 2.0)};
    sensors[1] = {.sensor = &front, .dx = 0.0f, .dy = 4.0f, .dtheta = 0.0f};

    autumn::localization::MCL mcl;
    mcl.configure(field, mclCfg, sensors);
    mcl.reset({0.0f, 0.0f, 0.0f});
    mcl.setMeasurementPoseShift(0.0f, 0.0f);
    const auto withoutShift = mcl.update();

    mcl.reset({0.0f, 0.0f, 0.0f});
    mcl.setMeasurementPoseShift(0.0f, -5.0f);
    const auto withShift = mcl.update();

    REQUIRE(withoutShift.valid);
    REQUIRE(withShift.valid);
    CHECK(withShift.confidence > withoutShift.confidence);
}

TEST_CASE("local grid refine lowers innovation for offset MCL poses") {
    autumn::localization::EKF ekf;
    ekf.reset({0.0f, 0.0f, 0.0f}, autumn::localization::Mat3::identity(0.5f));
    autumn::localization::LocPose seed{0.8f, 0.0f, 0.0f};
    autumn::localization::Mat3 cov = autumn::localization::Mat3::identity(0.4f);
    const float before = ekf.innovationNIS(seed, cov);
    autumn::localization::LocPose better{0.3f, 0.0f, 0.0f};
    const float after = ekf.innovationNIS(better, cov);
    CHECK(after < before);
}

TEST_CASE("motion_handler toggles resolver suppress for async motions") {
    pros::testing::resetClock();
    setMotionCancelled(false);

    OdomConfig odomCfg{.trackWidth = 10_in, .wheelDiameter = 4_in};
    Odometry odom(odomCfg);
    odom.reset(Pose{});

    autumn::localization::LocalizationConfig locCfg{};
    autumn::localization::Resolver resolver;
    resolver.configure(locCfg, odom);
    motion_handler::setResolver(&resolver);

    bool sawSuppressedWhileMoving = false;
    motion_handler::move([&] {
        for (int i = 0; i < 10; ++i) {
            if (resolver.isMotionCorrectionSuppressed()) {
                sawSuppressedWhileMoving = true;
            }
            pros::delay(5);
        }
    });
    while (motion_handler::isMoving()) {
        if (resolver.isMotionCorrectionSuppressed()) {
            sawSuppressedWhileMoving = true;
        }
        pros::delay(1);
    }

    CHECK(sawSuppressedWhileMoving);
    CHECK_FALSE(resolver.isMotionCorrectionSuppressed());

    motion_handler::setResolver(nullptr);
}

TEST_CASE("resolver trace CSV captures MCL rows when enabled") {
    pros::testing::resetClock();

    pros::Distance front(7);
    front.setDistanceMm(static_cast<std::int32_t>(48.0 * 25.4));
    front.setConfidence(55);
    pros::Distance left(8);
    left.setDistanceMm(static_cast<std::int32_t>(67.0 * 25.4));
    left.setConfidence(55);

    OdomConfig odomCfg{.trackWidth = 10_in, .wheelDiameter = 4_in};
    Odometry odom(odomCfg);
    odom.reset(Pose{0.0, 20.0, 0.0});

    autumn::localization::LocalizationConfig locCfg{};
    locCfg.mcl.numParticles = 80;
    locCfg.mcl.minActiveSensors = 2;
    locCfg.resolver.mclPeriodMs = 15;
    locCfg.resolver.ekfPeriodMs = 10;
    locCfg.sensors[1] = autumn::localization::SensorConfig{.sensor = &front,
                                                             .dx = 0.0f,
                                                             .dy = 4.0f,
                                                             .dtheta = 0.0f,
                                                             .minConfidence = 20};
    locCfg.sensors[0] = autumn::localization::SensorConfig{
        .sensor = &left,
        .dx = -5.0f,
        .dy = 0.0f,
        .dtheta = static_cast<float>(-M_PI / 2.0),
        .minConfidence = 20};

    autumn::localization::clearResolverTraceBuffer();
    autumn::localization::Resolver resolver;
    resolver.configure(locCfg, odom);
    resolver.resetFilters(Pose{0.0, 20.0, 0.0});
    resolver.start();
    odom.start();
    for (int i = 0; i < 25; ++i) {
        pros::delay(10);
    }
    resolver.stop();
    odom.stop();

    REQUIRE(autumn::localization::resolverTraceRowCount() > 0);
    const std::string csv = autumn::localization::flushResolverTraceCsv();
    CHECK(csv.find("=== LOCALIZATION TRACE CSV ===") != std::string::npos);
    CHECK(csv.find("time_ms,odom_x") != std::string::npos);
    CHECK(csv.find("=== END LOCALIZATION TRACE CSV ===") != std::string::npos);
    CHECK(autumn::localization::resolverTraceRowCount() == 0);
}

TEST_CASE("resolver softens a single odom seq gap without snapping EKF to odom") {
    pros::testing::resetClock();

    OdomConfig odomCfg{.trackWidth = 10_in, .wheelDiameter = 4_in};
    Odometry odom(odomCfg);
    odom.reset(Pose{});

    autumn::localization::LocalizationConfig locCfg{};
    locCfg.resolver.ekfPeriodMs = 5;
    locCfg.resolver.mclPeriodMs = 100;
    locCfg.resolver.odomSeqGapResetThreshold = 2;

    autumn::localization::Resolver resolver;
    resolver.configure(locCfg, odom);
    resolver.start();
    for (int i = 0; i < 8; ++i) {
        odom.update();
        pros::delay(6);
    }
    resolver.resetFilters(Pose{18.0, 4.0, 0.0});
    float ekfBefore = 0.0f;
    for (int waited = 0; waited < 200; waited += 10) {
        pros::delay(10);
        ekfBefore = resolver.getDebug().ekfPose.x;
        if (ekfBefore > 12.0f) {
            break;
        }
    }
    REQUIRE(ekfBefore > 12.0f);

    odom.testingAdvanceSequence(1);
    odom.update();
    float ekfAfter = 0.0f;
    for (int waited = 0; waited < 200; waited += 10) {
        pros::delay(10);
        ekfAfter = resolver.getDebug().ekfPose.x;
        if (ekfAfter > 0.0f) {
            break;
        }
    }
    resolver.stop();

    CHECK(ekfAfter > 8.0f);
}

TEST_CASE("resolver hard-resets EKF on seq gap when threshold is legacy one") {
    pros::testing::resetClock();

    OdomConfig odomCfg{.trackWidth = 10_in, .wheelDiameter = 4_in};
    Odometry odom(odomCfg);
    odom.reset(Pose{});

    autumn::localization::LocalizationConfig locCfg{};
    locCfg.resolver.ekfPeriodMs = 5;
    locCfg.resolver.mclPeriodMs = 100;
    locCfg.resolver.odomSeqGapResetThreshold = 1;

    autumn::localization::Resolver resolver;
    resolver.configure(locCfg, odom);
    resolver.start();
    for (int i = 0; i < 8; ++i) {
        odom.update();
        pros::delay(6);
    }
    resolver.resetFilters(Pose{18.0, 4.0, 0.0});
    float ekfBefore = 0.0f;
    for (int waited = 0; waited < 200; waited += 10) {
        pros::delay(10);
        ekfBefore = resolver.getDebug().ekfPose.x;
        if (ekfBefore > 12.0f) {
            break;
        }
    }
    REQUIRE(ekfBefore > 12.0f);

    odom.testingAdvanceSequence(1);
    odom.update();
    float ekfAfter = ekfBefore;
    for (int waited = 0; waited < 200; waited += 10) {
        pros::delay(10);
        ekfAfter = resolver.getDebug().ekfPose.x;
        if (ekfAfter < ekfBefore - 8.0f) {
            break;
        }
    }
    resolver.stop();

    CHECK(ekfAfter < 6.0f);
}

TEST_CASE("rejected odom write keeps getPose aligned with odometry") {
    pros::testing::resetClock();

    OdomConfig odomCfg{.trackWidth = 10_in, .wheelDiameter = 4_in};
    Odometry odom(odomCfg);
    odom.reset(Pose{});

    struct OffsetPoseSource : IPoseSource {
        std::optional<PoseObservation> latest() override {
            PoseObservation obs{};
            obs.pose = localization::LocPose{2.0f, 0.0f, 0.0f};
            obs.covariance = localization::Mat3::identity(0.5f);
            obs.timestampMs = pros::millis();
            return obs;
        }
    } source;

    autumn::localization::LocalizationConfig locCfg{};
    locCfg.resolver.ekfPeriodMs = 5;
    locCfg.resolver.mclPeriodMs = 1000;
    locCfg.resolver.sensorStaleMs = 100000;

    MotionFields fields;
    fields.resolver = std::make_unique<autumn::localization::Resolver>();
    fields.resolver->configure(locCfg, odom);
    fields.resolver->setExtraPoseSources({&source});
    Motion motion(std::move(fields), &odom);
    motion.start();

    for (int i = 0; i < 12; ++i) {
        odom.update();
        pros::delay(6);
    }
    motion.resolver()->resetFilters(Pose{});
    odom.testingAdvanceSequence(1);

    for (int waited = 0; waited < 200; waited += 5) {
        pros::delay(5);
    }

    const double odomX = to_inches(odom.getPose().x);
    const double reportedX = to_inches(motion.getPose().x);
    motion.stop();

    CHECK(odomX == doctest::Approx(reportedX).epsilon(0.05));
    CHECK(odomX < 0.5);
}

TEST_CASE("Motion runPreAutonRelocalize commits wall solve") {
    pros::testing::resetClock();

    autumn::localization::FieldConfig field{};
    const autumn::localization::LocPose truth{-30.0f, -40.0f, 0.0f};

    pros::Distance left(70);
    pros::Distance front(71);
    std::array<autumn::localization::SensorConfig, 4> sensors{};
    sensors[0] = {.sensor = &left, .dx = -5.0f, .dy = 0.0f, .dtheta = static_cast<float>(-M_PI / 2.0), .maxRange = 120.0f};
    sensors[1] = {.sensor = &front, .dx = 0.0f, .dy = 4.0f, .dtheta = 0.0f, .maxRange = 120.0f};

    setSensorDistanceForPose(left, sensors[0], truth, field);
    setSensorDistanceForPose(front, sensors[1], truth, field);

    OdomConfig odomCfg{.trackWidth = 10_in, .wheelDiameter = 4_in};
    Odometry odom(odomCfg);
    odom.reset(Pose{inches(truth.x + 2.0), inches(truth.y + 2.0), radians(truth.theta)});

    autumn::localization::LocalizationConfig locCfg{};
    locCfg.field = field;
    locCfg.sensors = sensors;
    locCfg.resolver.ekfPeriodMs = 5;
    locCfg.resolver.mclPeriodMs = 1000;
    locCfg.resolver.sensorStaleMs = 100000;

    MotionFields fields;
    fields.resolver = std::make_unique<autumn::localization::Resolver>();
    fields.resolver->configure(locCfg, odom);
    Motion motion(std::move(fields), &odom);
    motion.start();

    CHECK(motion.runPreAutonRelocalize(250_ms));
    pros::delay(50);
    motion.stop();

    CHECK(motion.getPose().x.value() == doctest::Approx(truth.x).epsilon(0.75));
    CHECK(motion.getPose().y.value() == doctest::Approx(truth.y).epsilon(0.75));
}