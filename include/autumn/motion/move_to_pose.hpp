#pragma once

#include "autumn/motion/motion_common.hpp"
#include "autumn/util/pose.hpp"
#include "autumn/util/units.hpp"

namespace autumn {

struct MoveToPoseParams {
    bool reversed = false;
    // How far the carrot sits back along the target heading, as a fraction of distance.
    double lead = 0.6;
    // LemLib shape: 0 means "use the drivetrain's configured drift".
    double horizontalDrift = 0.0;
    Number maxLateralSpeed = Number(1.0);
    Number minLateralSpeed = Number(0.0);
    Number maxAngularSpeed = Number(1.0);
    Length earlyExitRange = 0_in;
    // Non-zero: exit on mikLib line-settle flip and hold this side voltage for chaining (mV).
    double chainMinVoltageMv = 0.0;
};

void moveToPose(Pose target, Time timeout, MoveToPoseParams params, MotionSettings settings);

} // namespace autumn
