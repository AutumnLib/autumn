#pragma once

#include "autumn/util/units.hpp"

#include "pros/distance.hpp"
#include "pros/rtos.hpp"

namespace autumn::hardware {

struct DistanceReading {
    Length distance{0_in};
    int confidence = -1;
    int objectSize = -1;
    double objectVelocity = 0.0;
    bool valid = false;
};

/** V5 Distance sensor with disconnect resilience (holds last good reading). */
class Distance {
public:
    virtual ~Distance() = default;
    virtual DistanceReading read() const = 0;
    virtual bool isConnected() const = 0;
};

class V5Distance : public Distance {
public:
    explicit V5Distance(pros::Distance* sensor);

    DistanceReading read() const override;
    bool isConnected() const override;

private:
    pros::Distance* sensor_ = nullptr;
    mutable DistanceReading lastGood_{};
    mutable bool haveLastGood_ = false;
    mutable pros::Mutex mutex_;
};

} // namespace autumn::hardware