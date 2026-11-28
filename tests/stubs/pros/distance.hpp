#pragma once

#include "pros/error.h"

#include <cstdint>
#include <vector>

namespace pros {

class Distance {
public:
    explicit Distance(std::int32_t port) : port_(port) { lastCreated_ = this; }

    std::int32_t get_distance() const { return connected_ ? distanceMm_ : PROS_ERR; }

    std::int32_t get_confidence() const { return connected_ ? confidence_ : PROS_ERR; }

    std::int32_t get_object_size() const { return connected_ ? objectSize_ : PROS_ERR; }

    double get_object_velocity() const { return connected_ ? objectVelocity_ : PROS_ERR_F; }

    int port() const { return port_; }

    void setDistanceMm(std::int32_t mm) const { distanceMm_ = mm; }
    void setConfidence(std::int32_t c) const { confidence_ = c; }
    void setObjectSize(std::int32_t s) const { objectSize_ = s; }
    void setObjectVelocity(double v) const { objectVelocity_ = v; }
    void setConnected(bool connected) const { connected_ = connected; }

    static Distance* lastCreated() { return lastCreated_; }

private:
    std::int32_t port_ = 0;
    mutable std::int32_t distanceMm_ = 0;
    mutable std::int32_t confidence_ = 50;
    mutable std::int32_t objectSize_ = 200;
    mutable double objectVelocity_ = 0.0;
    mutable bool connected_ = true;
    static inline Distance* lastCreated_ = nullptr;
};

} // namespace pros