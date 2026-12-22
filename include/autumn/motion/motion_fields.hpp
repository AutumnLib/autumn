#pragma once

#include "autumn/chassis/idrivetrain.hpp"
#include "autumn/control/iscalar_controller.hpp"
#include "autumn/localization/fusion.hpp"
#include "autumn/localization/ipose_source.hpp"
#include "autumn/localization/odometry.hpp"
#include "autumn/motion/motion_common.hpp"

#include <memory>
#include <vector>

namespace autumn {

struct MotionFields {
    std::unique_ptr<IDrivetrain> drivetrain;
    std::unique_ptr<IScalarController> lateral;
    std::unique_ptr<IScalarController> angular;
    std::unique_ptr<Odometry> odometry;
    // Parity plan names this Resolver; implementation is still localization::Fusion (rename deferred).
    std::unique_ptr<localization::Fusion> resolver;
    std::vector<std::unique_ptr<IPoseSource>> extraSources;
    MotionSettings settings;
};

} // namespace autumn