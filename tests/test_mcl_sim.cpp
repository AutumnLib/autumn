#include "doctest.h"

#include "autumn/localization/mcl.hpp"
#include "autumn/localization/odom_delta.hpp"

#include "pros/distance.hpp"

#include <array>
#include <cmath>

namespace {

float rayToWallInches(float sx, float sy, float dirX, float dirY, const autumn::localization::FieldConfig& field) {
    float tMin = 1e9f;
    const float eps = 1e-6f;
    if (std::fabs(dirX) > eps) {
        for (float wallX : {field.minX, field.maxX}) {
            const float t = (wallX - sx) / dirX;
            if (t > 0.0f) {
                tMin = std::min(tMin, t);
            }
        }
    }
    if (std::fabs(dirY) > eps) {
        for (float wallY : {field.minY, field.maxY}) {
            const float t = (wallY - sy) / dirY;
            if (t > 0.0f) {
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
    sensor.setConfidence(58);
}

struct MclSimPlant {
    autumn::localization::FieldConfig field{};
    std::array<autumn::localization::SensorConfig, 4> sensors{};
    pros::Distance left{80};
    pros::Distance front{81};
    autumn::localization::LocPose truth{};
    autumn::localization::MCL mcl;

    explicit MclSimPlant(autumn::localization::MCLConfig cfg, autumn::localization::LocPose truthPose)
        : truth(truthPose) {
        sensors[0] = {.sensor = &left, .dx = -5.0f, .dy = 0.0f, .dtheta = static_cast<float>(-M_PI / 2.0), .maxRange = 120.0f};
        sensors[1] = {.sensor = &front, .dx = 0.0f, .dy = 4.0f, .dtheta = 0.0f, .maxRange = 120.0f};
        mcl.configure(field, cfg, sensors);
        mcl.reset(truth);
        syncSensors();
    }

    void syncSensors() { setSensorDistanceForPose(left, sensors[0], truth, field); }

    autumn::localization::MCLMeasurement scan() {
        syncSensors();
        setSensorDistanceForPose(front, sensors[1], truth, field);
        return mcl.update();
    }
};

} // namespace

TEST_CASE("mcl sim: wide init converges on static wall readings") {
    const autumn::localization::LocPose truth{-18.0f, 26.0f, 0.1f};
    autumn::localization::MCLConfig cfg{};
    cfg.numParticles = 200;
    cfg.initStdXY = 30.0f;
    cfg.resampleEssRatio = 0.35f;

    MclSimPlant plant(cfg, truth);
    float best = 1e9f;
    for (int i = 0; i < 25; ++i) {
        const auto meas = plant.scan();
        REQUIRE(meas.valid);
        best = std::min(best, meas.pose.distance(truth));
        if (best < 3.5f) {
            break;
        }
    }
    CHECK(best < 4.0f);
}

TEST_CASE("mcl sim: forward odom steps stay consistent with walls") {
    const autumn::localization::LocPose start{-12.0f, 10.0f, 0.0f};
    autumn::localization::MCLConfig cfg{};
    cfg.numParticles = 180;

    MclSimPlant plant(cfg, start);
    autumn::localization::LocPose truth = start;
    for (int step = 0; step < 8; ++step) {
        truth.y += 3.0f;
        plant.truth = truth;
        autumn::OdomDelta delta{};
        delta.localY = 3.0f;
        delta.dt = 0.02f;
        plant.mcl.predict(delta);
        const auto meas = plant.scan();
        REQUIRE(meas.valid);
        CHECK(meas.pose.distance(truth) < 6.0f);
    }
}

TEST_CASE("mcl sim: outlier burst then good scans recovers track") {
    const autumn::localization::LocPose truth{22.0f, -14.0f, -0.05f};
    autumn::localization::MCLConfig cfg{};
    cfg.numParticles = 160;
    cfg.finishCorrectionFreshFraction = 0.18f;
    cfg.finishCorrectionLikelihoodRatio = 0.9f;
    cfg.resampleEssRatio = 1.0f;

    MclSimPlant plant(cfg, truth);
    REQUIRE(plant.scan().valid);

    plant.left.setDistanceMm(static_cast<std::int32_t>(4.0 * 25.4));
    plant.front.setDistanceMm(static_cast<std::int32_t>(4.0 * 25.4));
    (void)plant.mcl.update();

    float best = 1e9f;
    for (int i = 0; i < 12; ++i) {
        const auto meas = plant.scan();
        REQUIRE(meas.valid);
        best = std::min(best, meas.pose.distance(truth));
    }
    CHECK(best < 5.0f);
}