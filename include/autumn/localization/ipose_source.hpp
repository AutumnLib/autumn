#pragma once

#include "autumn/localization/math.hpp"

#include <cstdint>
#include <optional>

namespace autumn {

struct PoseObservation {
    localization::LocPose pose{};
    localization::Mat3 covariance = localization::Mat3::identity(1.0f);
    std::uint32_t timestampMs = 0;
};

class IPoseSource {
public:
    virtual std::optional<PoseObservation> latest() = 0;
    virtual ~IPoseSource() = default;
};

} // namespace autumn