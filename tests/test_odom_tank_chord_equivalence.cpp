#include "doctest.h"

#include <cmath>

// Host proof that Autumn tank-only forward (average L/R travel, then chord in integrate)
// matches RW odomStep when both sides use arcToChord with symmetric track offsets.
//
// RW uses one delta_heading_rad for chord on every wheel. Autumn often sets deltaHeading
// from the IMU while forward still comes from drivetrain encoders only. If IMU dθ and
// encoder-implied dθ diverge, the two models can disagree even though this slice is exact
// when dθ is shared. That split is intentional parity risk, not fixed here.

namespace {

double arcToChordRw(double wheelDeltaIn, double deltaHeadingRad, double trackOffsetIn) {
    if (std::abs(deltaHeadingRad) < 1e-9) {
        return wheelDeltaIn;
    }
    return 2.0 * std::sin(deltaHeadingRad / 2.0) *
           (wheelDeltaIn / deltaHeadingRad + trackOffsetIn);
}

double rwPerSideMeanChord(double dLeftIn, double dRightIn, double deltaHeadingRad, double trackWidthIn) {
    const double half = trackWidthIn / 2.0;
    const double leftChord = arcToChordRw(dLeftIn, deltaHeadingRad, -half);
    const double rightChord = arcToChordRw(dRightIn, deltaHeadingRad, half);
    return (leftChord + rightChord) / 2.0;
}

double autumnAverageThenChordFactor(double dLeftIn, double dRightIn, double deltaHeadingRad) {
    const double forwardMean = (dLeftIn + dRightIn) / 2.0;
    if (std::abs(deltaHeadingRad) < 1e-9) {
        return forwardMean;
    }
    const double factor = 2.0 * std::sin(deltaHeadingRad / 2.0) / deltaHeadingRad;
    return factor * forwardMean;
}

void checkEquivalent(double dLeftIn, double dRightIn, double deltaHeadingRad, double trackWidthIn) {
    const double rw = rwPerSideMeanChord(dLeftIn, dRightIn, deltaHeadingRad, trackWidthIn);
    const double autumn = autumnAverageThenChordFactor(dLeftIn, dRightIn, deltaHeadingRad);
    MESSAGE("dL=", dLeftIn, " dR=", dRightIn, " dθ=", deltaHeadingRad, " track=", trackWidthIn);
    CHECK(rw == doctest::Approx(autumn).epsilon(1e-12));
    CHECK(autumn == doctest::Approx(rw).epsilon(1e-12));
}

} // namespace

TEST_CASE("tank chord: average-then-chord equals RW per-side mean (symmetric track)") {
    SUBCASE("plan golden case") {
        checkEquivalent(1.0, 1.4, 0.2, 10.0);
        const double inches =
            autumnAverageThenChordFactor(1.0, 1.4, 0.2);
        CHECK(inches == doctest::Approx(1.198).epsilon(0.001));
    }

    SUBCASE("straight line") {
        checkEquivalent(2.5, 2.5, 0.0, 12.0);
    }

    SUBCASE("equal sides in turn") {
        checkEquivalent(0.75, 0.75, -0.35, 10.5);
    }

    SUBCASE("skewed sides") {
        checkEquivalent(0.2, 1.8, 0.5, 11.0);
        checkEquivalent(-0.3, 0.9, -0.15, 9.0);
    }

    SUBCASE("small heading") {
        checkEquivalent(1.0, 1.05, 1e-4, 10.0);
    }
}