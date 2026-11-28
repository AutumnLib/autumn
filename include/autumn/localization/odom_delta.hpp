#pragma once

#include "autumn/util/pose.hpp"

#include <cstdint>

namespace autumn {

/** Local odometry increment: lateral (+left), forward (+), heading (rad), dt (s). */
struct OdomDelta {
    float localX = 0.0f;
    float localY = 0.0f;
    float deltaTheta = 0.0f;
    float dt = 0.01f;
    std::uint32_t seq = 0;
};

struct OdomSnapshot {
    Pose pose{};
    std::uint32_t seq = 0;
};

} // namespace autumn