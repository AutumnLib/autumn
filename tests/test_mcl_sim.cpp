#include "doctest.h"

#include "autumn/localization/mcl.hpp"
#include "autumn/localization/odom_delta.hpp"

#include "pros/distance.hpp"

#include <array>
#include <cmath>
#include <optional>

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

void invalidateSensor(pros::Distance& sensor) {
    sensor.setDistanceMm(0);
    sensor.setConfidence(0);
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
    }

    void syncSensor(std::size_t index) {
        pros::Distance* sensor = sensors[index].sensor;
        if (sensor == nullptr) {
            return;
        }
        setSensorDistanceForPose(*sensor, sensors[index], truth, field);
    }

    autumn::localization::MCLMeasurement scan(bool useLeft = true, bool useFront = true) {
        if (useLeft) {
            syncSensor(0);
        } else {
            invalidateSensor(left);
        }
        if (useFront) {
            syncSensor(1);
        } else {
            invalidateSensor(front);
        }
        return mcl.update();
    }

    void predictForward(float inches, float dt = 0.02f) {
        autumn::OdomDelta delta{};
        delta.localY = inches;
        delta.dt = dt;
        mcl.predict(delta);
    }

    void predictArc(float forwardIn, float deltaThetaRad, float dt = 0.02f) {
        autumn::OdomDelta delta{};
        delta.localY = forwardIn;
        delta.deltaTheta = deltaThetaRad;
        delta.dt = dt;
        mcl.predict(delta);
        truth.theta = autumn::localization::wrapRad(truth.theta + deltaThetaRad);
        const float avgHeading = truth.theta - deltaThetaRad * 0.5f;
        const float sinH = std::sin(avgHeading);
        const float cosH = std::cos(avgHeading);
        truth.x += forwardIn * sinH;
        truth.y += forwardIn * cosH;
    }

    float localizeWithin(int maxScans, float toleranceIn, bool useLeft = true, bool useFront = true) {
        float best = 1e9f;
        for (int i = 0; i < maxScans; ++i) {
            const auto meas = scan(useLeft, useFront);
            if (meas.valid) {
                best = std::min(best, meas.pose.distance(truth));
            }
        }
        return best;
    }
};

autumn::localization::MCLConfig defaultSimCfg() {
    autumn::localization::MCLConfig cfg{};
    cfg.numParticles = 180;
    cfg.initStdXY = 12.0f;
    cfg.resampleEssRatio = 0.4f;
    return cfg;
}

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
        plant.predictForward(3.0f);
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

TEST_CASE("mcl sim: pose grid on the 144 in field converges with two sensors") {
    autumn::localization::MCLConfig cfg = defaultSimCfg();
    cfg.numParticles = 200;
    cfg.initStdXY = 14.0f;

    constexpr int gridN = 3;
    // 3×3 grid inside the default 144" FieldConfig ([-72,72] square).
    constexpr float coords[gridN] = {-48.0f, 0.0f, 48.0f};

    int converged = 0;
    const int totalCells = gridN * gridN;
    MclSimPlant plant(cfg, autumn::localization::LocPose{0.0f, 0.0f, 0.0f});
    for (int ix = 0; ix < gridN; ++ix) {
        for (int iy = 0; iy < gridN; ++iy) {
            const autumn::localization::LocPose truth{coords[ix], coords[iy], 0.2f * static_cast<float>(ix - iy)};
            plant.truth = truth;
            plant.mcl.reset(truth);
            float best = 1e9f;
            for (int scan = 0; scan < 35; ++scan) {
                const auto meas = plant.scan();
                if (meas.valid) {
                    best = std::min(best, meas.pose.distance(truth));
                }
            }
            CAPTURE(ix);
            CAPTURE(iy);
            CAPTURE(best);
            if (best < 7.0f) {
                ++converged;
            }
        }
    }
    // Grid samples the 144" square; require strong convergence on most cells.
    CHECK(converged >= totalCells - 2);
}

TEST_CASE("mcl sim: arc motion script stays localized") {
    autumn::localization::MCLConfig cfg = defaultSimCfg();
    cfg.numParticles = 200;

    const autumn::localization::LocPose start{8.0f, -20.0f, 0.25f};
    MclSimPlant plant(cfg, start);
    REQUIRE(plant.scan().valid);

    float worst = 0.0f;
    for (int step = 0; step < 14; ++step) {
        plant.predictArc(2.5f, 0.08f);
        const auto meas = plant.scan();
        REQUIRE(meas.valid);
        const float err = meas.pose.distance(plant.truth);
        worst = std::max(worst, err);
        CHECK(err < 10.0f);
        CHECK(meas.ess > 1.0f);
        CHECK(meas.activeSensors >= cfg.minActiveSensors);
    }
    CHECK(worst < 8.0f);
}

TEST_CASE("mcl sim: left-only dropout with minActiveSensors 1") {
    autumn::localization::MCLConfig cfg = defaultSimCfg();
    cfg.minActiveSensors = 1;
    cfg.numParticles = 160;

    const autumn::localization::LocPose truth{-30.0f, 40.0f, -0.2f};
    MclSimPlant plant(cfg, truth);

    const auto both = plant.scan(true, true);
    REQUIRE(both.valid);
    CHECK(both.activeSensors == 2);

    const auto leftOnly = plant.scan(true, false);
    REQUIRE(leftOnly.valid);
    CHECK(leftOnly.activeSensors == 1);
    CHECK(leftOnly.pose.distance(truth) < 12.0f);
    CHECK(leftOnly.ess > 0.5f);

    const auto frontOnly = plant.scan(false, true);
    REQUIRE(frontOnly.valid);
    CHECK(frontOnly.activeSensors == 1);
    CHECK(frontOnly.pose.distance(truth) < 12.0f);
}

TEST_CASE("mcl sim: default two-sensor gate rejects single-sensor dropout") {
    autumn::localization::MCLConfig cfg = defaultSimCfg();
    REQUIRE(cfg.minActiveSensors == 2);

    MclSimPlant plant(cfg, autumn::localization::LocPose{10.0f, 10.0f, 0.0f});
    REQUIRE(plant.scan(true, true).valid);

    const auto leftOnly = plant.scan(true, false);
    CHECK_FALSE(leftOnly.valid);
    CHECK(leftOnly.activeSensors == 1);

    const auto frontOnly = plant.scan(false, true);
    CHECK_FALSE(frontOnly.valid);
    CHECK(frontOnly.activeSensors == 1);
}

TEST_CASE("mcl sim: ESS rises after resample on repeated static scans") {
    autumn::localization::MCLConfig cfg = defaultSimCfg();
    cfg.numParticles = 120;
    cfg.initStdXY = 22.0f;
    cfg.resampleEssRatio = 0.55f;

    MclSimPlant plant(cfg, autumn::localization::LocPose{15.0f, -8.0f, 0.4f});

    std::optional<float> essAfterLow;
    float maxEss = 0.0f;
    for (int i = 0; i < 20; ++i) {
        const auto meas = plant.scan();
        REQUIRE(meas.valid);
        maxEss = std::max(maxEss, meas.ess);
        if (meas.ess < cfg.resampleEssRatio * static_cast<float>(cfg.numParticles) * 0.9f) {
            essAfterLow = meas.ess;
        }
        CHECK(meas.confidence >= 0.0f);
        CHECK(meas.confidence <= 1.0f);
    }
    CHECK(maxEss > static_cast<float>(cfg.numParticles) * 0.15f);
    if (essAfterLow.has_value()) {
        CHECK(maxEss > *essAfterLow);
    }
}