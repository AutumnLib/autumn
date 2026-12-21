#include "doctest.h"

#include "autumn/localization/ekf.hpp"
#include "autumn/localization/math.hpp"
#include "autumn/localization/odom_delta.hpp"

#include <cmath>
#include <cstdint>

using namespace autumn::localization;

namespace {

bool isSymmetric(const Mat3& p, float tol) {
    for (int r = 0; r < 3; ++r) {
        for (int c = r + 1; c < 3; ++c) {
            if (std::fabs(p.m[r][c] - p.m[c][r]) > tol) {
                return false;
            }
        }
    }
    return true;
}

bool diagonalFiniteAndPositive(const Mat3& p) {
    for (int i = 0; i < 3; ++i) {
        if (!std::isfinite(p.m[i][i]) || p.m[i][i] <= 0.0f) {
            return false;
        }
    }
    return true;
}

std::uint32_t lcg(std::uint32_t& state) {
    state = state * 1664525u + 1013904223u;
    return state;
}

float uniform(std::uint32_t& state, float lo, float hi) {
    const float u = static_cast<float>(lcg(state)) / static_cast<float>(UINT32_MAX);
    return lo + (hi - lo) * u;
}

} // namespace

TEST_CASE("EKF covariance stays symmetric and positive definite after predict and Joseph update") {
    std::uint32_t rng = 0xC0FFEEu;
    EKF ekf;
    EKFConfig cfg{};
    ekf.setConfig(cfg);

    for (int trial = 0; trial < 400; ++trial) {
        const float x0 = uniform(rng, -40.0f, 40.0f);
        const float y0 = uniform(rng, -40.0f, 40.0f);
        const float t0 = uniform(rng, -3.14f, 3.14f);
        const float v0 = uniform(rng, 1e-4f, 9.0f);
        ekf.reset({x0, y0, t0}, Mat3::identity(v0));

        autumn::OdomDelta delta{};
        delta.localX = uniform(rng, -2.0f, 2.0f);
        delta.localY = uniform(rng, -6.0f, 6.0f);
        delta.deltaTheta = uniform(rng, -0.4f, 0.4f);
        delta.dt = uniform(rng, 0.005f, 0.05f);
        ekf.predict(delta);
        const Mat3 afterPredict = ekf.covariance();
        CHECK(isSymmetric(afterPredict, 1e-4f));
        CHECK(diagonalFiniteAndPositive(afterPredict));

        LocPose meas = ekf.state();
        meas.x += uniform(rng, -1.0f, 1.0f);
        meas.y += uniform(rng, -1.0f, 1.0f);
        meas.theta += uniform(rng, -0.2f, 0.2f);
        Mat3 r = Mat3::identity(uniform(rng, 0.2f, 2.0f));
        r.m[2][2] = uniform(rng, 0.05f, 0.5f);
        ekf.update(meas, r);
        const Mat3 afterUpdate = ekf.covariance();
        CHECK(isSymmetric(afterUpdate, 1e-4f));
        CHECK(diagonalFiniteAndPositive(afterUpdate));
    }
}
