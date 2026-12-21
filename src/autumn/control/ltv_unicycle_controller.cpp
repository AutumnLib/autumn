#include "autumn/control/ltv_unicycle_controller.hpp"

#include <cassert>

namespace autumn {

ChassisSpeeds LtvUnicycleController::calculate(const Pose& current, const Pose& target, double referenceVelocityIps,
                                               double referenceOmegaRadps) const {
    (void)current;
    (void)target;
    (void)referenceVelocityIps;
    (void)referenceOmegaRadps;
    (void)maxXErrorIn_;
    (void)maxYErrorIn_;
    (void)maxThetaErrorRad_;
    (void)maxVelocityIps_;
    (void)maxAngularVelocityRadps_;
#ifndef NDEBUG
    assert(!"LtvUnicycleController is not implemented");
#endif
    return {};
}

void ltvUnicycleDeferred() {}
} // namespace autumn
