#pragma once

#include "autumn/control/pid.hpp"
#include "autumn/util/units.hpp"

namespace autumn {

struct DrivetrainSpec {
    double trackWidthIn = 10.5;
    double wheelDiameterIn = 4.0;
    double gearRatio = 1.0;

    Length trackWidth() const { return inches(trackWidthIn); }
    Length wheelDiameter() const { return inches(wheelDiameterIn); }
};

struct PIDDefaults {
    // dt-based PID. LemLib 0.5 per-tick gains convert at 10 ms as kI*100 and kD/100.
    PID lateral{10.0, 0.0, 0.03, 5.0, true};
    PID angular{3.0, 0.0, 0.2, 5.0, true};
};

} // namespace autumn