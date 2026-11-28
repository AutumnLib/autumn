#include "autumn/hardware/distance.hpp"

#include "pros/error.h"

namespace autumn::hardware {

V5Distance::V5Distance(pros::Distance* sensor) : sensor_(sensor) {}

DistanceReading V5Distance::read() const {
    mutex_.take();
  if (sensor_ == nullptr) {
        mutex_.give();
        return haveLastGood_ ? lastGood_ : DistanceReading{};
    }

    const std::int32_t distMm = sensor_->get_distance();
    if (distMm <= 0 || distMm == PROS_ERR) {
        mutex_.give();
        return haveLastGood_ ? lastGood_ : DistanceReading{};
    }

    DistanceReading out{};
    out.distance = inches(static_cast<double>(distMm) / 25.4);
    out.valid = true;
    if (distMm >= 200) {
        const std::int32_t conf = sensor_->get_confidence();
        if (conf != PROS_ERR) {
            out.confidence = conf;
        }
    }
    const std::int32_t size = sensor_->get_object_size();
    if (size != PROS_ERR) {
        out.objectSize = size;
    }
    out.objectVelocity = sensor_->get_object_velocity();

    lastGood_ = out;
    haveLastGood_ = true;
    mutex_.give();
    return out;
}

bool V5Distance::isConnected() const {
    if (sensor_ == nullptr) {
        return false;
    }
    const std::int32_t distMm = sensor_->get_distance();
    return distMm != PROS_ERR;
}

} // namespace autumn::hardware