#include "doctest.h"

#include "autumn/localization/ekf.hpp"
#include "autumn/localization/math.hpp"
#include "autumn/localization/odom_delta.hpp"

#include <cmath>
#include <cstdint>

using namespace autumn::localization;

namespace {

std::uint32_t lcg(std::uint32_t& state) {
    state = state * 1664525u + 1013904223u;
    return state;
}

float uniform(std::uint32_t& state, float lo, float hi) {
    const float u = static_cast<float>(lcg(state)) / static_cast<float>(UINT32_MAX);
    return lo + (hi - lo) * u;
}

float boxMuller(std::uint32_t& state) {
    const float u1 = std::max(uniform(state, 1e-6f, 1.0f), 1e-6f);
    const float u2 = uniform(state, 0.0f, 1.0f);
    return std::sqrt(-2.0f * std::log(u1)) * std::cos(2.0f * static_cast<float>(M_PI) * u2);
}

LocPose predictPoseOnly(LocPose pose, const autumn::OdomDelta& delta) {
    const float dx = delta.localX;
    const float dy = delta.localY;
    const float dtheta = delta.deltaTheta;
    const float avgHeading = pose.theta + dtheta * 0.5f;
    pose.x += dy * std::sin(avgHeading) + dx * -std::cos(avgHeading);
    pose.y += dy * std::cos(avgHeading) + dx * std::sin(avgHeading);
    pose.theta = wrapRad(pose.theta + dtheta);
    return pose;
}

void scalePlanarMeasurementCovariance(Mat3& covariance, float scale) {
    covariance.m[0][0] *= scale;
    covariance.m[0][1] *= scale;
    covariance.m[1][0] *= scale;
    covariance.m[1][1] *= scale;
}

} // namespace

TEST_CASE("inflated MCL covariance keeps planar NIS within chi-squared bound") {
    constexpr float kCorrelationScale = 4.0f;
    constexpr float nisGate = 9.21f; // χ² 2 dof, ~99%
    constexpr float rangeStd = 0.35f;
    constexpr int trials = 600;

    std::uint32_t rng = 0xA11CEu;
    int exceed = 0;

    for (int trial = 0; trial < trials; ++trial) {
        LocPose truth{uniform(rng, -5.0f, 5.0f), uniform(rng, -5.0f, 5.0f), 0.0f};

        EKF ekf;
        EKFConfig ekfCfg{};
        ekf.setConfig(ekfCfg);
        ekf.reset(truth, Mat3::identity(1.0f));

        autumn::OdomDelta delta{};
        delta.localY = uniform(rng, 0.2f, 1.5f) + boxMuller(rng) * 0.05f;
        delta.deltaTheta = boxMuller(rng) * 0.03f;
        delta.dt = 0.01f;

        truth = predictPoseOnly(truth, delta);
        ekf.predict(delta);

        LocPose measurement = truth;
        measurement.x += boxMuller(rng) * rangeStd;
        measurement.y += boxMuller(rng) * rangeStd;

        Mat3 measurementCovariance{};
        measurementCovariance.m[0][0] = rangeStd * rangeStd;
        measurementCovariance.m[1][1] = rangeStd * rangeStd;
        measurementCovariance.m[2][2] = 0.25f;
        scalePlanarMeasurementCovariance(measurementCovariance, kCorrelationScale);

        measurement.theta = ekf.state().theta;
        measurementCovariance.m[0][2] = 0.0f;
        measurementCovariance.m[1][2] = 0.0f;
        measurementCovariance.m[2][0] = 0.0f;
        measurementCovariance.m[2][1] = 0.0f;

        const float nis = ekf.innovationNISPlanar(measurement, measurementCovariance);
        if (nis > nisGate) {
            ++exceed;
        }
    }

    CHECK(exceed <= static_cast<int>(trials * 0.12));
}